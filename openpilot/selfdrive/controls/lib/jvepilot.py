"""Shared jvePilot hybrid-ACC helpers.

jvePilot only modulates the stock ACC set speed / follow distance through virtual steering-wheel
button presses, so every feature here is scoped to Chrysler/FCA cars running stock ACC
(pcmCruise and no openpilot longitudinal control). Other cars must behave exactly like upstream.
"""
from openpilot.cereal import log
from openpilot.common.constants import CV

LongitudinalPersonality = log.LongitudinalPersonality
LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource

# ACC Eco: max target-speed lead over current speed while accelerating (m/s), by setting 0=Off (uncapped), 1=Eco 1, 2=Eco 2
ECO_HEADROOM = {0: None, 1: 3.0, 2: 1.8}

# Floor-cancel safety guard: cancels stock ACC when pinned at the ~20 mph minimum set-speed floor
# and failing to brake for a high-confidence close slow/stopped vision lead (e.g. radar dropout).
FLOOR_CANCEL_MAX_HUD_SPEED = 9.2   # m/s (~20.6 mph)
FLOOR_CANCEL_MIN_VEGO = 2.0        # m/s (~4.5 mph)
FLOOR_CANCEL_VEGO_MARGIN = 0.4     # m/s below HUD set speed
FLOOR_CANCEL_MAX_DECEL = -0.25     # m/s^2 (stock ACC is not braking / is accelerating)
FLOOR_CANCEL_A_TARGET = -1.5       # m/s^2 (openpilot demanding hard braking)
FLOOR_CANCEL_LEAD_MIN_PROB = 0.75
FLOOR_CANCEL_LEAD_MAX_DIST = 25.0  # m
FLOOR_CANCEL_LEAD_MAX_VEL = 3.5    # m/s (~7.8 mph)
FLOOR_CANCEL_DWELL_FRAMES = 35     # 0.35 s @ 100 Hz

# Auto Follow: speed thresholds (m/s) for stepping stock ACC follow-distance bars 1->2, 2->3 and 3->4.
# Raised above 12-18 mph urban stop-and-go with a ~3.4 mph hysteresis band to prevent 1<->2 bar hunting.
AUTO_FOLLOW_THRESHOLDS = {
  1: (7.6, 13.4, 21.5),   # Relaxed profile: 17 / 30 / 48 mph (longer distance sooner)
  2: (9.4, 16.1, 25.5),   # Standard profile: 21 / 36 / 57 mph
  3: (11.2, 18.8, 29.1),  # Aggressive profile: 25 / 42 / 65 mph (closer following)
}
AUTO_FOLLOW_HYST = 1.5  # m/s (~3.4 mph; 6.7 mph total deadband)
AUTO_FOLLOW_DWELL_FRAMES = 300  # 3.0 s @ 100 Hz sustained demand before stepping follow-distance bars

# Positive target-speed sentinel (m/s) keeping CC.actuators.speed > 0 whenever jvePilot ACC control is active
JVE_MIN_TARGET_SPEED = 0.1

# The planner MPC follow gap tracks the stock ACC bar setting so both agree on how closely to follow
BARS_TO_PERSONALITY = {
  1: LongitudinalPersonality.aggressive,
  2: LongitudinalPersonality.standard,
  3: LongitudinalPersonality.relaxed,
  4: LongitudinalPersonality.relaxed,
}

# Only lower the stock ACC set speed for a lead the driving model is confident about. On radarless
# CUSW (vision-only leads) this avoids phantom slowdowns; stock ACC radar still handles real leads.
LEAD_MIN_PROB = 0.5


def jve_supported(CP) -> bool:
  return CP.brand == "chrysler" and CP.pcmCruise and not CP.openpilotLongitudinalControl


def update_auto_follow_bars(bars: int, v_ego: float, profile: int) -> int:
  """Step follow-distance bars (1..4) up/down with speed, using hysteresis. Returns the new bar count."""
  thresholds = AUTO_FOLLOW_THRESHOLDS.get(profile)
  if thresholds is None:
    return bars
  bars = min(max(int(bars), 1), 4)
  while bars < 4 and v_ego > thresholds[bars - 1] + AUTO_FOLLOW_HYST:
    bars += 1
  while bars > 1 and v_ego < thresholds[bars - 2] - AUTO_FOLLOW_HYST:
    bars -= 1
  return bars


def get_jve_target_speed(CS, long_plan, model_v2, eco: int, acc_braking: bool,
                         radar_lead_distance: float = 0.0, e2e_speed: bool = True) -> float:
  """Target stock-ACC set speed (m/s) that CarController steers toward with virtual button presses.

  Never exceeds the driver's max (CS.vCruise). Lowers the set speed for curves/traffic from the plan, optionally
  undershoots while braking (ACC Braking), caps how far above current speed it asks for (ACC Eco), and refuses to
  lower the set speed for a low-confidence lead unless confirmed by hardware radar.
  """
  v_cruise = CS.vCruise * CV.KPH_TO_MS
  # NOTE: capnp enum readers don't hash like ints, so compare with == rather than using a dict lookup.
  source = long_plan.longitudinalPlanSource
  lead_idx = 0 if source == LongitudinalPlanSource.lead0 else (1 if source == LongitudinalPlanSource.lead1 else None)
  e2e_active = (source == LongitudinalPlanSource.e2e)
  radar_lead = 0.0 < radar_lead_distance < 250.0

  if e2e_active and len(model_v2.velocity.x) > 0:
    # In openpilot 1.0, long_plan.speeds is lead-only MPC; Springbock's E2E speed trajectory is in modelV2.velocity.x
    plan_speeds = model_v2.velocity.x
  else:
    plan_speeds = long_plan.speeds
  if len(plan_speeds) == 0:
    return float(max(0.0, v_cruise))
  if CS.cruiseState.standstill:
    return float(max(0.0, float(CS.cruiseState.speed) if CS.cruiseState.speed > 0 else v_cruise))
  eco_headroom = ECO_HEADROOM.get(eco, ECO_HEADROOM[1])
  if e2e_active and not e2e_speed:
    # E2E speed modulation disabled: keep Cruise + Eco headroom without E2E slowdowns/stops
    v_open = v_cruise if eco_headroom is None else min(v_cruise, float(CS.vEgo) + eco_headroom)
    return float(max(JVE_MIN_TARGET_SPEED,
                     v_cruise if float(CS.vEgo) >= v_cruise - 2.0 else v_open))

  a_target = float(long_plan.aTarget)
  v_ego = float(CS.vEgo)
  near_idx = min(5, len(plan_speeds) - 1)
  far_idx = min(12, len(plan_speeds) - 1)
  end_idx = min(16, len(plan_speeds) - 1)
  v_plan = min(float(plan_speeds[near_idx]), float(plan_speeds[far_idx]), v_ego + a_target * 1.5)
  v_traj = max(float(plan_speeds[near_idx]), float(plan_speeds[far_idx]), float(plan_speeds[end_idx]))

  if long_plan.shouldStop:
    v_target = 0.0
  elif a_target < -0.1:
    v_target = min(v_cruise, v_plan)
    if acc_braking:
      # ACC Braking: set the cruise speed below the target so the car starts slowing sooner
      v_target = min(v_target, v_ego + a_target * 2.5)
  elif v_plan >= v_cruise - 0.5 and v_ego >= v_cruise - 2.0:
    v_target = v_cruise
  elif a_target <= 0:
    if lead_idx is not None:
      v_target = min(v_cruise, v_traj if v_traj < v_ego else max(v_plan, v_ego))
    elif e2e_active:
      # Highway chatter deadband: ignore mild E2E dips within 1.0 m/s of vEgo so ACC set speed doesn't oscillate
      if v_traj < v_ego - 1.0:
        v_target = min(v_cruise, v_traj)
      elif a_target < -0.02:
        if CS.cruiseState.speed > 0:
          v_target = min(v_cruise, float(CS.cruiseState.speed))
        else:
          v_target = min(v_cruise, max(v_plan, v_ego))
      else:
        # Flat open-road E2E (-0.02 <= a_target <= 0.0): allow climbing toward v_cruise / Eco headroom
        v_open = v_cruise if eco_headroom is None else min(v_cruise, v_ego + eco_headroom)
        v_target = max(v_open, min(v_cruise, float(CS.cruiseState.speed))) if CS.cruiseState.speed > 0 else v_open
    else:
      v_target = v_cruise
  else:
    v_target = v_cruise if eco_headroom is None else min(v_cruise, v_ego + eco_headroom)
    if lead_idx is not None:
      if v_traj < v_ego:
        v_target = min(v_target, v_traj)
      else:
        v_lead_headroom = v_ego + max(a_target * 3.5, 1.5)
        if eco_headroom is not None:
          v_lead_headroom = min(v_lead_headroom, v_ego + eco_headroom)
        v_target = min(v_target, max(v_traj, v_lead_headroom))
    elif e2e_active:
      # Keep E2E slowdowns, but don't cap open-road acceleration to flat modelV2.velocity.x
      if v_traj < v_ego - 1.0:
        v_target = min(v_target, v_traj)

  # Don't lower the stock ACC set speed for a low-confidence (possibly phantom) lead unless radar confirms one.
  if lead_idx is not None and not radar_lead:
    leads = model_v2.leadsV3
    lead_prob = float(leads[lead_idx].prob) if len(leads) > lead_idx else 0.0
    if lead_prob < LEAD_MIN_PROB:
      v_target = max(v_target, float(CS.cruiseState.speed))

  # Never raise the stock ACC set speed (which sends RES+ / ACC_Accel) while the planner wants to decelerate
  if (a_target < -0.05 or long_plan.shouldStop) and CS.cruiseState.speed > 0:
    v_target = min(v_target, float(CS.cruiseState.speed))

  # CarController treats CC.actuators.speed == 0.0 as jvePilot disabled; clamp active targets > 0 so
  # shouldStop / hard braking still step stock ACC down to its minimum set speed.
  return float(max(JVE_MIN_TARGET_SPEED, v_target))


def jve_should_cancel_for_lead(CS, long_plan, model_v2) -> bool:
  """Return True when stock ACC is pinned at its minimum floor and not braking for a close slow/stopped vision lead."""
  if not CS.cruiseState.enabled or CS.gasPressed or CS.brakePressed or CS.standstill:
    return False
  hud = float(CS.cruiseState.speed)
  v_ego = float(CS.vEgo)
  if not (v_ego > FLOOR_CANCEL_MIN_VEGO and 0.0 < hud <= FLOOR_CANCEL_MAX_HUD_SPEED and v_ego < hud - FLOOR_CANCEL_VEGO_MARGIN):
    return False
  if float(CS.aEgo) <= FLOOR_CANCEL_MAX_DECEL:
    return False
  if not (float(long_plan.aTarget) < FLOOR_CANCEL_A_TARGET or bool(long_plan.shouldStop)):
    return False
  if len(model_v2.leadsV3) == 0:
    return False
  lead0 = model_v2.leadsV3[0]
  return (float(lead0.prob) >= FLOOR_CANCEL_LEAD_MIN_PROB and
          len(lead0.x) > 0 and 0.0 < float(lead0.x[0]) < FLOOR_CANCEL_LEAD_MAX_DIST and
          len(lead0.v) > 0 and float(lead0.v[0]) < FLOOR_CANCEL_LEAD_MAX_VEL)
