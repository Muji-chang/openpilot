import math

from cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  COAST_CONFIRM_TIME, STOP_DISTANCE, get_safe_obstacle_distance, get_stopped_equivalence_factor, get_T_FOLLOW,
)

MIN_COAST_SPEED = 15.0 * CV.KPH_TO_MS
MAX_COAST_SPEED = 50.0 * CV.KPH_TO_MS
MIN_MOVING_LEAD_SPEED = 10.0 * CV.KPH_TO_MS
MAX_APPROACH_SPEED_DROP = 3.0 * CV.KPH_TO_MS
MIN_COAST_ACCEL = -0.50  # m/s²
MAX_COAST_ACCEL = -0.18
MIN_HEADWAY = 2.5  # s
MIN_TTC = 8.0
EXTRA_FOLLOW_GAP = 3.0  # m beyond the MPC following distance
MIN_LEAD_ACCEL = -0.4  # m/s²
CLOSING_SPEED_DEADBAND = 0.3  # m/s
RELAXED_CLOSING_DEADBAND = 0.2  # m/s
RELAXED_LOOKAHEAD = 1.0  # s of mild lead deceleration
RELAXED_FOLLOW_HEADWAY = 3.0  # s beyond the standstill gap
LEAD_LOSS_COAST_TIME = 1.0  # s
RELAXED_FOLLOW_ACCEL_RISE = 0.5  # m/s³
RELAXED_COAST_EASE_OFF = 1.2  # m/s³, unwind positive acceleration within the pause


def coast_allowed(v_ego, coast_accel, *, low_speed, early):
  return (low_speed if v_ego < MAX_COAST_SPEED else early) and MIN_COAST_ACCEL <= coast_accel <= MAX_COAST_ACCEL


class RelaxedCruiseRecovery:
  """Carry the gentle acceleration limits from established following into cruise."""
  def __init__(self, dt):
    self.dt = dt
    self.confirm_frames = max(1, round(COAST_CONFIRM_TIME / dt))
    self.coast_frames = round(LEAD_LOSS_COAST_TIME / dt)
    self.reset()

  def reset(self):
    self.active = False
    self.follow_frames = 0
    self.remaining = 0
    self.coasted = False

  def update(self, *, allowed, following, has_lead, can_coast):
    """Return whether to coast this cycle. Never wait to process a new lead."""
    if not allowed:
      self.reset()
      return False
    if following:
      self.follow_frames = min(self.follow_frames + 1, self.confirm_frames)
      self.remaining = 0
      self.active = False
      self.coasted = False
      return False

    if self.follow_frames >= self.confirm_frames:
      self.active = True
      self.remaining = self.coast_frames
    self.follow_frames = 0
    # An opening gap with a visible lead needs a smooth ramp, without a pause.
    if has_lead or not can_coast:
      self.remaining = 0
      self.coasted = False
    if self.remaining > 0:
      self.remaining -= 1
      self.coasted = True
      return True
    return False

  def accel_limit(self, previous, coasting):
    if coasting:
      return max(0., previous - RELAXED_COAST_EASE_OFF * self.dt)
    # Ramp out of mild coasting without carrying a braking request into a new follow.
    limit = previous + RELAXED_FOLLOW_ACCEL_RISE * self.dt
    if self.coasted and MAX_COAST_ACCEL <= previous < 0.:
      return limit
    self.coasted = False
    return max(0., limit)


def get_comfort_leads(v_ego, radar_state, personality):
  """Leave close cut-ins, stopped traffic and stronger braking to the normal planner."""
  if not math.isfinite(v_ego) or v_ego < MIN_COAST_SPEED:
    return []

  leads = [lead for lead in (radar_state.leadOne, radar_state.leadTwo) if lead.status]
  follow_gap = v_ego * get_T_FOLLOW(personality)
  for lead in leads:
    if (not all(math.isfinite(x) for x in (lead.dRel, lead.vLead, lead.aLeadK)) or
        lead.vLead < MIN_MOVING_LEAD_SPEED or lead.aLeadK < MIN_LEAD_ACCEL):
      return []
    # Reserve extra space when the lead would stop in less distance than we would.
    braking_gap = get_stopped_equivalence_factor(v_ego) - get_stopped_equivalence_factor(lead.vLead)
    if lead.dRel < max(STOP_DISTANCE, follow_gap + max(0., braking_gap), (v_ego - lead.vLead) * MIN_TTC):
      return []
  return leads


def get_follow_coast_profile(v_ego, v_cruise, coast_accel, leads, personality, *, low_speed, early) -> tuple[float, float] | None:
  """Return a coasting cruise reference when approaching a moving lead with room to spare."""
  relaxed = personality == log.LongitudinalPersonality.relaxed
  if (not leads or not coast_allowed(v_ego, coast_accel, low_speed=low_speed, early=relaxed and early) or
      not math.isfinite(v_cruise) or v_ego > v_cruise):
    return None

  safe_obstacle_distance = get_safe_obstacle_distance(v_ego, get_T_FOLLOW(personality))
  deadband = RELAXED_CLOSING_DEADBAND if relaxed else CLOSING_SPEED_DEADBAND
  speed_drop = 0.0
  for lead in leads:
    min_gap = max(v_ego * MIN_HEADWAY,
                  safe_obstacle_distance - get_stopped_equivalence_factor(lead.vLead) + EXTRA_FOLLOW_GAP)
    if lead.dRel < min_gap:
      return None
    closing_speed = v_ego - lead.vLead
    if relaxed:
      # Anticipate gentle slowing without extrapolating a lead's acceleration away from us.
      closing_speed -= min(lead.aLeadK, 0.0) * RELAXED_LOOKAHEAD
    speed_drop = max(speed_drop, closing_speed - deadband)

  if speed_drop <= 0.0:
    return None
  return v_ego - min(speed_drop, MAX_APPROACH_SPEED_DROP), coast_accel
