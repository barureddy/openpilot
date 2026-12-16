#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.jvepilot import BARS_TO_PERSONALITY, jve_supported
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
_A_LAT_TURN_MAX = 2.0   # m/s^2 comfortable lateral acceleration limit for jvePilot slow-in-turns
_A_TURN_DECEL = 1.2     # m/s^2 comfortable lookahead deceleration approaching a turn
_TURN_PROFILE_SCALE = {1: 0.8, 2: 1.0, 3: 1.2}  # 1: Relaxed (Slower), 2: Standard, 3: Aggressive (Faster)


def get_turn_speed_limit(model_msg, v_ego: float, turn_profile: int = 2, roll: float = 0.0) -> float:
  if turn_profile <= 0 or len(model_msg.orientationRate.z) == 0 or len(model_msg.velocity.x) == 0:
    return V_CRUISE_MAX * CV.KPH_TO_MS

  ay_max = _A_LAT_TURN_MAX * _TURN_PROFILE_SCALE.get(turn_profile, 1.0)
  v_turn_min = V_CRUISE_MAX * CV.KPH_TO_MS
  n_pts = min(len(model_msg.orientationRate.z), len(model_msg.velocity.x), len(ModelConstants.T_IDXS))
  for i in range(n_pts):
    v_pred = max(float(model_msg.velocity.x[i]), 3.0)
    yaw_rate = float(model_msg.orientationRate.z[i])
    lat_accel = abs(v_pred * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll)
    curvature = lat_accel / (v_pred ** 2)
    if curvature > 1e-4:
      v_curve = math.sqrt(ay_max / curvature)
      t_lookahead = max(ModelConstants.T_IDXS[i] - 1.0, 0.0)
      dist = max(v_ego * t_lookahead, 0.0)
      v_allowed = math.sqrt(v_curve ** 2 + 2.0 * _A_TURN_DECEL * dist)
      v_turn_min = min(v_turn_min, v_allowed)
  return v_turn_min


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.jve_supported = jve_supported(CP)
    self.jve_acc_control = False
    self.jve_slow_in_turns = 2

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    cc_seen = sm.seen['carControl'] if hasattr(sm, 'seen') else ('carControl' in sm)
    cc_jve_active = (sm['carControl'].actuators.speed > 0) if cc_seen else self.jve_acc_control
    jve_active = self.jve_supported and cc_jve_active
    if jve_active:
      v_cruise = min(v_cruise, get_turn_speed_limit(sm['modelV2'], v_ego, self.jve_slow_in_turns,
                                                    roll=sm['vehicleParameters'].roll))
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else (
      not sm['selfdriveState'].enabled or (jve_active and (sm['carState'].gasPressed or sm['carState'].brakePressed)))
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    if jve_active and cc_seen:
      # Follow the stock ACC bar setting that controlsd's Auto Follow requests (0 = driver/manual, keep personality)
      mpc_personality = BARS_TO_PERSONALITY.get(int(sm['carControl'].hudControl.leadDistanceBars), personality)
    else:
      mpc_personality = personality

    self.mpc.set_weights(prev_accel_constraint, personality=mpc_personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=mpc_personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      # jvePilot hybrid ACC feeds modelV2 leads into MPC for openpilot 1.0 E2E lead-accel fusion
      leads = sm['modelV2'].leadsV3
      has_model_leads = (len(leads) >= 2 and
                         all(len(leads[i].a) == len(ModelConstants.LEAD_T_IDXS) for i in range(2)))
      model_v2 = sm['modelV2'] if (jve_active and has_model_leads) else None
      self.mpc.update(model_v2, sm['radarState'], personality=mpc_personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    v_cruise_ref = self.v_desired_filter.x if self.CP.openpilotLongitudinalControl else v_ego
    self.a_cruise = get_cruise_accel(v_cruise, v_cruise_ref, self.a_cruise, self.output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
