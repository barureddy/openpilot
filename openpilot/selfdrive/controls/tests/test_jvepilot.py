from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.jvepilot import (AUTO_FOLLOW_HYST, AUTO_FOLLOW_RELAXED_HIGHWAY_SPEED,
                                                       BARS_TO_PERSONALITY,
                                                       FLOOR_CANCEL_A_TARGET, FLOOR_CANCEL_LEAD_MAX_DIST,
                                                       FLOOR_CANCEL_LEAD_MAX_VEL, FLOOR_CANCEL_LEAD_MIN_PROB,
                                                       FLOOR_CANCEL_MAX_DECEL, FLOOR_CANCEL_MAX_HUD_SPEED,
                                                       FLOOR_CANCEL_MIN_VEGO, JVE_MIN_TARGET_SPEED, LEAD_MIN_PROB,
                                                       get_jve_target_speed, jve_should_cancel_for_lead,
                                                       jve_supported, update_auto_follow_bars)


def test_jve_supported():
  assert jve_supported(car.CarParams(brand="chrysler", pcmCruise=True, openpilotLongitudinalControl=False))
  assert not jve_supported(car.CarParams(brand="chrysler", pcmCruise=True, openpilotLongitudinalControl=True))
  assert not jve_supported(car.CarParams(brand="toyota", pcmCruise=True, openpilotLongitudinalControl=False))


def test_auto_follow_steps_and_hysteresis():
  # Aggressive (3) is always 1 bar; Standard/Default (2) is always 2 bars across all speeds
  for v in (0.0, 10.0, 20.0, 30.0, 40.0):
    assert update_auto_follow_bars(4, v, 3) == 1
    assert update_auto_follow_bars(1, v, 3) == 1
    assert update_auto_follow_bars(4, v, 2) == 2
    assert update_auto_follow_bars(1, v, 2) == 2

  # Relaxed/Conservative (1) uses 3 bars below ~45 mph and 4 bars on highway with hysteresis
  assert update_auto_follow_bars(1, 0.0, 1) == 3
  assert update_auto_follow_bars(3, AUTO_FOLLOW_RELAXED_HIGHWAY_SPEED + AUTO_FOLLOW_HYST - 0.01, 1) == 3
  assert update_auto_follow_bars(3, AUTO_FOLLOW_RELAXED_HIGHWAY_SPEED + AUTO_FOLLOW_HYST + 0.01, 1) == 4
  assert update_auto_follow_bars(4, AUTO_FOLLOW_RELAXED_HIGHWAY_SPEED - AUTO_FOLLOW_HYST + 0.01, 1) == 4
  assert update_auto_follow_bars(4, AUTO_FOLLOW_RELAXED_HIGHWAY_SPEED - AUTO_FOLLOW_HYST - 0.01, 1) == 3
  assert update_auto_follow_bars(4, 0.0, 1) == 3


def test_auto_follow_off_profile_is_noop():
  assert update_auto_follow_bars(3, 30.0, 0) == 3


def test_bars_map_to_valid_personalities():
  valid = set(log.LongitudinalPersonality.schema.enumerants.values())
  assert set(BARS_TO_PERSONALITY) == {1, 2, 3, 4}
  assert all(p in valid for p in BARS_TO_PERSONALITY.values())


# ---- get_jve_target_speed (uses real capnp readers, like controlsd) ----


def _inputs(v_ego=30.0, v_cruise_kph=113.0, acc_set_kph=113.0, a_target=0.0, plan_v=None, source="cruise", lead_probs=()):
  CS = car.CarState(vEgo=v_ego, vCruise=v_cruise_kph, cruiseState={"speed": acc_set_kph * CV.KPH_TO_MS}).as_reader()
  plan = log.LongitudinalPlan.new_message()
  plan.aTarget = a_target
  plan.speeds = [plan_v if plan_v is not None else v_ego] * 17
  plan.longitudinalPlanSource = source
  model = log.ModelDataV2.new_message()
  leads = model.init("leadsV3", len(lead_probs))
  for i, p in enumerate(lead_probs):
    leads[i].prob = p
  return CS, plan.as_reader(), model.as_reader()


def test_target_holds_driver_max_when_cruising():
  v = get_jve_target_speed(*_inputs(v_ego=31.0, plan_v=31.4), eco=1, acc_braking=True)
  assert abs(v - 113 * CV.KPH_TO_MS) < 1e-3


def test_target_never_exceeds_driver_max():
  v = get_jve_target_speed(*_inputs(v_ego=20.0, a_target=1.0, plan_v=60.0), eco=0, acc_braking=True)
  assert v <= 113 * CV.KPH_TO_MS + 1e-6


def test_eco_limits_headroom():
  # Eco Off (0) has no headroom cap and targets v_cruise directly
  v_off = get_jve_target_speed(*_inputs(v_ego=20.0, v_cruise_kph=113.0, a_target=1.0, plan_v=25.0), eco=0, acc_braking=True)
  assert abs(v_off - 113.0 * CV.KPH_TO_MS) < 1e-3
  for eco, headroom in ((1, 3.0), (2, 1.8)):
    v = get_jve_target_speed(*_inputs(v_ego=20.0, a_target=1.0, plan_v=25.0), eco=eco, acc_braking=True)
    assert abs(v - (20.0 + headroom)) < 1e-6


def test_acc_braking_toggle_undershoots_only_when_enabled():
  args = _inputs(v_ego=25.0, a_target=-1.0, plan_v=24.0, source="lead0", lead_probs=(0.95,))
  with_braking = get_jve_target_speed(*args, eco=1, acc_braking=True)
  without = get_jve_target_speed(*args, eco=1, acc_braking=False)
  assert abs(with_braking - (25.0 - 2.5)) < 1e-3
  assert abs(without - (25.0 - 1.5)) < 1e-3  # v_plan = min(24, vEgo + 1.5 * aTarget)


def test_low_confidence_lead_does_not_lower_set_speed():
  acc_set = 100.0
  for source, probs in (("lead0", (LEAD_MIN_PROB - 0.2,)), ("lead1", (0.95, 0.3)), ("lead0", ())):
    v = get_jve_target_speed(*_inputs(v_ego=27.0, acc_set_kph=acc_set, a_target=-1.5, plan_v=24.0,
                                      source=source, lead_probs=probs), eco=1, acc_braking=True)
    assert v >= acc_set * CV.KPH_TO_MS - 1e-6, (source, probs)


def test_radar_lead_distance_overrides_low_vision_prob():
  v = get_jve_target_speed(*_inputs(v_ego=27.0, acc_set_kph=100.0, a_target=-1.5, plan_v=24.0,
                                    source="lead0", lead_probs=(0.2,)), eco=1, acc_braking=True,
                           radar_lead_distance=20.0)
  assert v < 100.0 * CV.KPH_TO_MS


def test_fast_highway_lead_does_not_slow_below_planner_target():
  v = get_jve_target_speed(*_inputs(v_ego=27.0, acc_set_kph=105.0, a_target=-0.3, plan_v=25.5,
                                    source="lead0", lead_probs=(0.95,)), eco=1, acc_braking=True,
                           radar_lead_distance=23.0)
  assert v >= 25.0 - 2.5 * 0.3 - 1e-6


def test_standstill_holds_current_acc_set_speed():
  CS, plan, model = _inputs(v_ego=0.0, v_cruise_kph=105.0, acc_set_kph=48.0)
  CS_rw = car.CarState.new_message(**CS.to_dict())
  CS_rw.cruiseState.standstill = True
  v = get_jve_target_speed(CS_rw.as_reader(), plan, model, eco=1, acc_braking=True)
  assert abs(v - 48.0 * CV.KPH_TO_MS) < 1e-3


def test_confident_lead_lowers_set_speed():
  v = get_jve_target_speed(*_inputs(v_ego=27.0, acc_set_kph=100.0, a_target=-1.5, plan_v=24.0,
                                    source="lead1", lead_probs=(0.2, 0.9)), eco=1, acc_braking=True)
  assert v < 100.0 * CV.KPH_TO_MS


def test_curve_slowdown_not_affected_by_lead_gate():
  # cruise-sourced deceleration (e.g. slow-in-turns) still lowers the set speed with no lead present
  v = get_jve_target_speed(*_inputs(v_ego=30.0, a_target=-1.0, plan_v=28.0, source="cruise"), eco=1, acc_braking=False)
  assert v < 30.0


def test_moderate_confidence_lead_lowers_set_speed():
  # 0.50-0.69 prob leads tracked by longitudinal MPC must still lower the set speed
  v = get_jve_target_speed(*_inputs(v_ego=20.0, v_cruise_kph=80.0, acc_set_kph=80.0, a_target=-0.8, plan_v=16.0,
                                    source="lead0", lead_probs=(0.55,)), eco=1, acc_braking=True)
  assert v < 80.0 * CV.KPH_TO_MS


def test_decel_never_raises_set_speed_above_current_acc_speed():
  # When vCruise drifted above the current ACC set speed, braking for a lead must never command a higher set speed (RES+)
  v = get_jve_target_speed(*_inputs(v_ego=25.0, v_cruise_kph=113.0, acc_set_kph=72.0, a_target=-0.4, plan_v=24.0,
                                    source="lead0", lead_probs=(0.8,)), eco=1, acc_braking=False)
  assert v <= 72.0 * CV.KPH_TO_MS + 1e-6


def test_confident_lead_caps_target_speed_before_hard_braking():
  # SEG16 10:49:55 scenario: slow lead ahead caps planned trajectory at ~5.8 m/s (13 mph) while aTarget transitions +0.4 -> -0.05
  for a_target in (0.4, 0.05, -0.05):
    v = get_jve_target_speed(*_inputs(v_ego=7.5, v_cruise_kph=95.0, acc_set_kph=95.0, a_target=a_target, plan_v=5.8,
                                      source="lead1", lead_probs=(0.58, 0.85)), eco=1, acc_braking=True)
    assert v <= 5.8 + 1e-6, a_target


def test_should_stop_and_hard_braking_return_positive_target():
  # CarController gates jvePilot on CC.actuators.speed > 0, so active targets must stay > 0 even when shouldStop is True
  CS, plan, model = _inputs(v_ego=12.0, v_cruise_kph=72.0, acc_set_kph=51.5, a_target=-1.5, plan_v=0.0)
  plan_rw = log.LongitudinalPlan.new_message(**plan.to_dict())
  plan_rw.shouldStop = True
  v_stop = get_jve_target_speed(CS, plan_rw.as_reader(), model, eco=1, acc_braking=True)
  assert v_stop == JVE_MIN_TARGET_SPEED

  v_hard_brake = get_jve_target_speed(*_inputs(v_ego=5.0, v_cruise_kph=72.0, acc_set_kph=51.5, a_target=-3.0, plan_v=2.0),
                                      eco=1, acc_braking=True)
  assert v_hard_brake == JVE_MIN_TARGET_SPEED


def test_lead_pull_away_receives_set_speed_headroom():
  # Nov 21 Seg 27 scenario: lead accelerating away (vEgo=16.1 m/s, v_traj=16.2 m/s, a_target=+0.45 m/s^2);
  # set-speed target must get headroom above v_ego instead of clamping to v_traj (+0.1 m/s) and starving stock ACC.
  v = get_jve_target_speed(*_inputs(v_ego=16.1, v_cruise_kph=112.7, acc_set_kph=58.0, a_target=0.45,
                                    plan_v=16.2, source="lead0", lead_probs=(0.9,)), eco=1, acc_braking=True)
  assert abs(v - (16.1 + 0.45 * 3.5)) < 1e-3

  # Mild negative a_target (-0.01) while lead is moving with us (v_traj >= v_ego) must not command below v_ego
  v_steady = get_jve_target_speed(*_inputs(v_ego=22.7, v_cruise_kph=112.7, acc_set_kph=80.0, a_target=-0.01,
                                           plan_v=22.8, source="lead0", lead_probs=(0.9,)), eco=1, acc_braking=True)
  assert v_steady >= 22.7


def test_longitudinal_planner_jve_turn_limit_and_personality():
  import sys
  from types import SimpleNamespace
  import numpy as np
  from openpilot.selfdrive.controls.lib.jvepilot import BARS_TO_PERSONALITY
  sys.modules.setdefault("setproctitle", SimpleNamespace(getproctitle=lambda: "", setproctitle=lambda _: None))
  try:
    import openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc  # noqa: F401
  except ModuleNotFoundError:
    class _DummyMpc:
      def __init__(self, dt=0.05):
        self.v_solution = np.full(13, 20.0)
        self.a_solution = np.zeros(13)
        self.j_solution = np.zeros(12)
        self.crash_cnt = 0
        self.source = log.LongitudinalPlan.LongitudinalPlanSource.cruise
        self.solve_time = 0.0
      def set_weights(self, *args, **kwargs): pass
      def set_cur_state(self, *args, **kwargs): pass
      def update(self, *args, **kwargs): pass
    sys.modules.setdefault(
      "openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc",
      SimpleNamespace(LongitudinalMpc=_DummyMpc, LongitudinalPlanSource=log.LongitudinalPlan.LongitudinalPlanSource,
                      T_IDXS=np.linspace(0.0, 10.0, 13)),
    )
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

  CP = car.CarParams(brand="chrysler", pcmCruise=True, openpilotLongitudinalControl=False,
                     steerRatio=16.0, wheelbase=2.7, longitudinalActuatorDelay=0.5)
  planner = LongitudinalPlanner(CP, init_v=20.0)
  planner.jve_acc_control = True
  planner.jve_slow_in_turns = 2

  seen_personalities = []
  seen_mpc_inputs = []
  orig_mpc_update = planner.mpc.update

  def spy_mpc_update(modelV2, radarState, *args, **kwargs):
    seen_personalities.append(kwargs.get("personality"))
    seen_mpc_inputs.append(modelV2)
    return orig_mpc_update(modelV2, radarState, *args, **kwargs)

  planner.mpc.update = spy_mpc_update

  curved_model = log.ModelDataV2.new_message()
  curved_leads = curved_model.init("leadsV3", 2)
  for lead in curved_leads:
    lead.a = [0.0] * 6
  curved_model.velocity.x = [20.0] * 33
  curved_model.orientationRate.z = [0.25] * 33  # strong turn: ay = 5 m/s^2 > 2.0 m/s^2
  curved_model.action.desiredAcceleration = 1.0

  straight_model = log.ModelDataV2.new_message()
  straight_leads = straight_model.init("leadsV3", 2)
  for lead in straight_leads:
    lead.a = [0.0] * 6
  straight_model.velocity.x = [20.0] * 33
  straight_model.orientationRate.z = [0.0] * 33
  straight_model.action.desiredAcceleration = 1.0

  class MockSM(dict):
    def __init__(self, data, seen):
      super().__init__(data)
      self.seen = seen

  def make_sm(model_msg, bars, include_car_control=True, force_decel=False):
    cs = log.ControlsState.new_message()
    cs.forceDecel = force_decel
    data = {
      "carState": car.CarState(vEgo=20.0, vCruise=80.0).as_reader(),
      "controlsState": cs.as_reader(),
      "selfdriveState": log.SelfdriveState.new_message(
        enabled=True, personality=log.LongitudinalPersonality.standard
      ).as_reader(),
      "vehicleParameters": log.VehicleParameters.new_message().as_reader(),
      "radarState": log.RadarState.new_message().as_reader(),
      "modelV2": model_msg.as_reader(),
    }
    seen = {}
    if include_car_control:
      cc = car.CarControl(actuators={"speed": 20.0}, orientationNED=[0.0, 0.0, 0.0])
      cc.hudControl.leadDistanceBars = bars
      data["carControl"] = cc.as_reader()
      seen["carControl"] = True
    else:
      seen["carControl"] = False
    return MockSM(data, seen)

  # 1. With carControl present, leadDistanceBars maps via BARS_TO_PERSONALITY, modelV2 flows into MPC, and curve lowers a_cruise
  planner.update(make_sm(curved_model, bars=1, include_car_control=True))
  a_cruise_curved = planner.a_cruise
  assert seen_personalities[-1] == BARS_TO_PERSONALITY[1]
  assert seen_mpc_inputs[-1] is not None
  assert a_cruise_curved < 0.0

  # 2. With carControl absent (MockSM seen['carControl'] == False), falls back safely to selfdriveState.personality
  planner_straight = LongitudinalPlanner(CP, init_v=20.0)
  planner_straight.jve_acc_control = True
  planner_straight.jve_slow_in_turns = 2
  seen_straight = []
  seen_straight_models = []
  orig_update_2 = planner_straight.mpc.update

  def spy_update_2(modelV2, radarState, *args, **kwargs):
    seen_straight.append(kwargs.get("personality"))
    seen_straight_models.append(modelV2)
    return orig_update_2(modelV2, radarState, *args, **kwargs)

  planner_straight.mpc.update = spy_update_2
  planner_straight.update(make_sm(straight_model, bars=1, include_car_control=False))
  assert seen_straight[-1] == log.LongitudinalPersonality.standard
  assert seen_straight_models[-1] is not None
  assert planner_straight.a_cruise > a_cruise_curved

  # 3. With a plain dict (no .seen attribute and no 'carControl' key, as used in plant.py / test_cruise_speed.py)
  plain_dict_sm = dict(make_sm(straight_model, bars=1, include_car_control=False))
  planner_straight.update(plain_dict_sm)
  assert seen_straight[-1] == log.LongitudinalPersonality.standard

  # 4. With jve_acc_control=False (stock ACC), passes None for modelV2 (matches upstream)
  planner_stock = LongitudinalPlanner(CP)
  planner_stock.jve_acc_control = False
  seen_stock_models = []
  orig_update_stock = planner_stock.mpc.update

  def spy_update_stock(modelV2, radarState, *args, **kwargs):
    seen_stock_models.append(modelV2)
    return orig_update_stock(modelV2, radarState, *args, **kwargs)

  planner_stock.mpc.update = spy_update_stock
  planner_stock.update(make_sm(straight_model, bars=1, include_car_control=False))
  assert seen_stock_models[-1] is None

  # 5. Openpilot 1.0 E2E candidate (modelV2.action.desiredAcceleration + shouldStop) & forceDecel (A_FORCE_DECEL_MIN)
  e2e_stop_model = log.ModelDataV2.new_message()
  e2e_leads = e2e_stop_model.init("leadsV3", 2)
  for lead in e2e_leads:
    lead.a = [0.0] * 6
  e2e_stop_model.velocity.x = [10.0] * 33
  e2e_stop_model.orientationRate.z = [0.0] * 33
  e2e_stop_model.action.desiredAcceleration = -1.2
  e2e_stop_model.action.shouldStop = True
  planner.update(make_sm(e2e_stop_model, bars=2, include_car_control=True))
  assert planner.mpc.source == log.LongitudinalPlan.LongitudinalPlanSource.e2e
  assert planner.output_should_stop is True
  assert planner.output_a_target <= -1.2 + 1e-3

  planner.a_cruise = 0.0
  planner.output_a_target = 0.0
  for _ in range(20):
    planner.update(make_sm(straight_model, bars=2, include_car_control=True, force_decel=True))
  assert planner.a_cruise < -0.5  # uses v1.0 A_FORCE_DECEL_MIN (-1.2) rather than -0.5

  # 6. Partial leadsV3 (empty lead.a lists) safely passes None into mpc.update instead of crashing np.interp
  partial_model = log.ModelDataV2.new_message()
  partial_model.init("leadsV3", 2)
  partial_model.velocity.x = [20.0] * 33
  partial_model.orientationRate.z = [0.0] * 33
  planner.update(make_sm(partial_model, bars=2, include_car_control=True))
  assert seen_mpc_inputs[-1] is None

  # 7. Banked curve roll compensation in get_turn_speed_limit raises allowed turn speed
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_turn_speed_limit
  v_flat = get_turn_speed_limit(curved_model.as_reader(), v_ego=20.0, turn_profile=2, roll=0.0)
  v_banked = get_turn_speed_limit(curved_model.as_reader(), v_ego=20.0, turn_profile=2, roll=0.1)
  assert v_banked > v_flat

  # 8. Stock-ACC get_cruise_accel uses v_ego directly even when init_v=0.0 != v_ego=20.0
  planner_cold = LongitudinalPlanner(CP, init_v=0.0)
  planner_cold.jve_acc_control = True
  planner_cold.jve_slow_in_turns = 2
  planner_cold.update(make_sm(curved_model, bars=2, include_car_control=True))
  assert planner_cold.a_cruise < 0.0


def test_e2e_speed_toggle_and_chatter_deadband():
  # e2e_speed=False ignores E2E slowdowns/stops and targets v_cruise (or v_ego + eco_headroom when accelerating)
  CS, plan, model = _inputs(v_ego=25.0, v_cruise_kph=112.7, acc_set_kph=112.7,
                            a_target=-0.5, plan_v=18.0, source="e2e")
  plan_rw = log.LongitudinalPlan.new_message(**plan.to_dict())
  plan_rw.shouldStop = True
  model_rw = log.ModelDataV2.new_message(**model.to_dict())
  model_rw.velocity.x = [18.0] * 33
  v_cruise_only = get_jve_target_speed(CS, plan_rw.as_reader(), model_rw.as_reader(),
                                       eco=1, acc_braking=True, e2e_speed=False)
  assert abs(v_cruise_only - (25.0 + 3.0)) < 1e-3

  # e2e_speed=True highway chatter deadband: mild E2E dip (a=-0.05, v_traj=v_ego-0.3) holds current set speed
  CS_hwy, plan_hwy, model_hwy = _inputs(v_ego=25.0, v_cruise_kph=112.7, acc_set_kph=112.7,
                                        a_target=-0.05, plan_v=24.7, source="e2e")
  model_hwy_rw = log.ModelDataV2.new_message(**model_hwy.to_dict())
  model_hwy_rw.velocity.x = [24.7] * 33
  v_hwy = get_jve_target_speed(CS_hwy, plan_hwy, model_hwy_rw.as_reader(),
                               eco=1, acc_braking=True, e2e_speed=True)
  assert abs(v_hwy - 112.7 * CV.KPH_TO_MS) < 1e-3

  # Deeper E2E slowdown (v_traj < v_ego - 1.0) lowers target speed even if a_target is still > -0.1
  model_deep = log.ModelDataV2.new_message(**model_hwy.to_dict())
  model_deep.velocity.x = [23.5] * 33
  v_deep = get_jve_target_speed(CS_hwy, plan_hwy, model_deep.as_reader(),
                                eco=1, acc_braking=True, e2e_speed=True)
  assert abs(v_deep - 23.5) < 1e-3


def test_e2e_uses_springbock_model_velocity_x():
  # In openpilot 1.0, long_plan.speeds holds the fake-lead MPC trajectory on clear road while
  # Springbock's E2E speed plan lives in modelV2.velocity.x. Slowdowns still follow modelV2.velocity.x.
  CS, plan, model = _inputs(v_ego=25.0, v_cruise_kph=112.7, acc_set_kph=112.7,
                            a_target=-0.4, plan_v=35.0, source="e2e")
  model_rw = log.ModelDataV2.new_message(**model.to_dict())
  model_rw.velocity.x = [18.0] * 33
  v_slow = get_jve_target_speed(CS, plan, model_rw.as_reader(), eco=1, acc_braking=True)
  assert v_slow < 25.0
  assert abs(v_slow - 18.0) < 1e-3

  # On open road with non-negative E2E accel and flat modelV2.velocity.x, do NOT stall below v_cruise:
  # allow climbing via Eco headroom (Eco 1 -> +3.0 m/s, Eco 0 -> v_cruise).
  CS2, plan2, model2 = _inputs(v_ego=20.0, v_cruise_kph=112.7, acc_set_kph=72.0,
                               a_target=0.05, plan_v=35.0, source="e2e")
  model2_rw = log.ModelDataV2.new_message(**model2.to_dict())
  model2_rw.velocity.x = [20.1] * 33
  v_eco1 = get_jve_target_speed(CS2, plan2, model2_rw.as_reader(), eco=1, acc_braking=True)
  assert abs(v_eco1 - 23.0) < 1e-3
  v_eco0 = get_jve_target_speed(CS2, plan2, model2_rw.as_reader(), eco=0, acc_braking=True)
  assert abs(v_eco0 - 112.7 * CV.KPH_TO_MS) < 1e-3


def test_e2e_experimental_mode_modulates_target_speed():
  # E2E slowdowns still lower ACC set speed below v_ego
  v_slow = get_jve_target_speed(*_inputs(v_ego=25.0, v_cruise_kph=112.7, acc_set_kph=112.7,
                                         a_target=-0.5, plan_v=23.0, source="e2e"), eco=1, acc_braking=True)
  assert v_slow < 25.0

  # Flat/positive open-road E2E climbs smoothly via Eco headroom instead of stalling at v_ego
  v_flat = get_jve_target_speed(*_inputs(v_ego=20.0, v_cruise_kph=112.7, acc_set_kph=72.0,
                                         a_target=0.0, plan_v=20.2, source="e2e"), eco=1, acc_braking=True)
  assert abs(v_flat - 23.0) < 1e-3

  v_accel = get_jve_target_speed(*_inputs(v_ego=20.0, v_cruise_kph=112.7, acc_set_kph=72.0,
                                          a_target=0.5, plan_v=20.2, source="e2e"), eco=1, acc_braking=True)
  assert abs(v_accel - 23.0) < 1e-3

  # Mild negative dip (-0.05) holds current ACC set speed without dropping or accelerating
  v_dip = get_jve_target_speed(*_inputs(v_ego=20.0, v_cruise_kph=112.7, acc_set_kph=72.0,
                                        a_target=-0.05, plan_v=20.0, source="e2e"), eco=1, acc_braking=True)
  assert abs(v_dip - 72.0 * CV.KPH_TO_MS) < 1e-3


def test_e2e_positive_accel_does_not_pause_around_30mph():
  # Jan 1 1d--15 regression: coming out of a curve at ~33.5 mph (15.0 m/s) with aTarget=+0.08
  # and modelV2.velocity.x lagging at 29 mph (13.0 m/s) must never drag target down to 13.0 m/s.
  CS, plan, model = _inputs(v_ego=15.0, v_cruise_kph=105.0, acc_set_kph=50.0,
                            a_target=0.08, plan_v=16.5, source="e2e")
  model_rw = log.ModelDataV2.new_message(**model.to_dict())
  model_rw.velocity.x = [13.0] * 33
  assert abs(get_jve_target_speed(CS, plan, model_rw.as_reader(), eco=1, acc_braking=True) - 18.0) < 1e-3
  assert abs(get_jve_target_speed(CS, plan, model_rw.as_reader(), eco=0, acc_braking=True) - 105.0 * CV.KPH_TO_MS) < 1e-3


def test_jve_should_cancel_for_lead():
  def _make_case(enabled=True, gas=False, brake=False, standstill=False,
                 v_ego=7.3, a_ego=0.19, hud=8.94, a_target=-1.88, should_stop=False,
                 lead_prob=0.97, lead_x=17.8, lead_v=0.3):
    CS = car.CarState(vEgo=v_ego, aEgo=a_ego, gasPressed=gas, brakePressed=brake, standstill=standstill,
                      cruiseState={"enabled": enabled, "speed": hud, "standstill": standstill}).as_reader()
    plan = log.LongitudinalPlan.new_message(aTarget=a_target, shouldStop=should_stop).as_reader()
    model = log.ModelDataV2.new_message()
    if lead_prob is not None:
      leads = model.init("leadsV3", 1)
      leads[0].prob = lead_prob
      leads[0].x = [lead_x]
      leads[0].v = [lead_v]
    return CS, plan, model.as_reader()

  # Exact seg 49 truck-dropout scenario triggers cancel guard
  assert jve_should_cancel_for_lead(*_make_case())
  # shouldStop also triggers even if a_target is milder
  assert jve_should_cancel_for_lead(*_make_case(a_target=-1.0, should_stop=True))

  # Negative guards
  assert not jve_should_cancel_for_lead(*_make_case(enabled=False))
  assert not jve_should_cancel_for_lead(*_make_case(gas=True))
  assert not jve_should_cancel_for_lead(*_make_case(brake=True))
  assert not jve_should_cancel_for_lead(*_make_case(standstill=True))
  assert not jve_should_cancel_for_lead(*_make_case(v_ego=FLOOR_CANCEL_MIN_VEGO))
  assert not jve_should_cancel_for_lead(*_make_case(hud=FLOOR_CANCEL_MAX_HUD_SPEED + 0.1))
  assert not jve_should_cancel_for_lead(*_make_case(v_ego=8.7, hud=8.94))  # within 0.4 m/s of HUD
  assert not jve_should_cancel_for_lead(*_make_case(a_ego=FLOOR_CANCEL_MAX_DECEL))
  assert not jve_should_cancel_for_lead(*_make_case(a_target=FLOOR_CANCEL_A_TARGET, should_stop=False))
  assert not jve_should_cancel_for_lead(*_make_case(lead_prob=None))
  assert not jve_should_cancel_for_lead(*_make_case(lead_prob=FLOOR_CANCEL_LEAD_MIN_PROB - 0.05))
  assert not jve_should_cancel_for_lead(*_make_case(lead_x=FLOOR_CANCEL_LEAD_MAX_DIST))
  assert not jve_should_cancel_for_lead(*_make_case(lead_v=FLOOR_CANCEL_LEAD_MAX_VEL))


def test_desire_helper_aborts_lane_change_on_blindspot():
  import sys
  from types import SimpleNamespace
  sys.modules.setdefault("setproctitle", SimpleNamespace(getproctitle=lambda: "", setproctitle=lambda _: None))
  from openpilot.selfdrive.controls.lib.desire_helper import BLINDSPOT_ABORT_FRAMES, DesireHelper, LaneChangeState
  dh = DesireHelper()
  v_ego = 25.0
  # Blinker on -> preLaneChange
  dh.update(car.CarState(vEgo=v_ego, leftBlinker=True), lateral_active=True, lane_change_prob=1.0)
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  # Steering nudge with clear blindspot -> laneChangeStarting
  dh.update(car.CarState(vEgo=v_ego, leftBlinker=True, steeringPressed=True, steeringTorque=10.0),
            lateral_active=True, lane_change_prob=1.0)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting
  assert dh.desire == log.Desire.laneChangeLeft
  # Transient single-frame blindspot spike does not abort
  dh.update(car.CarState(vEgo=v_ego, leftBlinker=True, leftBlindspot=True), lateral_active=True, lane_change_prob=1.0)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting
  dh.update(car.CarState(vEgo=v_ego, leftBlinker=True, leftBlindspot=False), lateral_active=True, lane_change_prob=1.0)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting
  assert dh.desire == log.Desire.laneChangeLeft
  # Sustained blindspot across BLINDSPOT_ABORT_FRAMES aborts back to preLaneChange and clears desire
  for _ in range(BLINDSPOT_ABORT_FRAMES):
    dh.update(car.CarState(vEgo=v_ego, leftBlinker=True, leftBlindspot=True), lateral_active=True, lane_change_prob=1.0)
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  assert dh.desire == log.Desire.none
