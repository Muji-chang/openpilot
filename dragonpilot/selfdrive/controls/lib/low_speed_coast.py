import math
from typing import NamedTuple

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
COMFORT_CLOSING_DEADBAND = 0.2  # m/s
COMFORT_LOOKAHEAD = 1.0  # s of mild lead deceleration
COMFORT_FOLLOW_HEADWAY = 3.0  # s beyond the standstill gap
COAST_EASE_OFF = 1.2  # m/s³


class ComfortProfile(NamedTuple):
  accel_factor: float  # fraction of the normal speed-dependent ceiling
  accel_rise: float  # m/s³
  coast_time: float  # s after losing an established lead


SHORT_GAP = ComfortProfile(0.90, 0.7, 0.5)
MEDIUM_GAP = ComfortProfile(0.85, 0.6, 0.8)
LONG_GAP = ComfortProfile(0.80, 0.5, 1.0)


def get_comfort_profile(personality) -> ComfortProfile | None:
  if personality == log.LongitudinalPersonality.aggressive:
    return SHORT_GAP
  if personality == log.LongitudinalPersonality.standard:
    return MEDIUM_GAP
  if personality == log.LongitudinalPersonality.relaxed:
    return LONG_GAP
  return None


def coast_allowed(v_ego, coast_accel, *, low_speed, early):
  return (low_speed if v_ego < MAX_COAST_SPEED else early) and MIN_COAST_ACCEL <= coast_accel <= MAX_COAST_ACCEL


def anticipated_closing_speed(v_ego, lead):
  return v_ego - lead.vLead - min(lead.aLeadK, 0.) * COMFORT_LOOKAHEAD


def smooth_mpc_weights(profile, v_ego, leads):
  if profile is None:
    return False
  # At the two shorter gaps, retain the original braking response when closing
  # without room to coast. The positive acceleration limits still apply.
  return profile == LONG_GAP or not any(
    lead.dRel < v_ego * MIN_HEADWAY and anticipated_closing_speed(v_ego, lead) > COMFORT_CLOSING_DEADBAND for lead in leads
  )


class ComfortCruiseRecovery:
  """Carry the gentle acceleration limits from established following into cruise."""
  def __init__(self, dt):
    self.dt = dt
    self.confirm_frames = max(1, round(COAST_CONFIRM_TIME / dt))
    self.reset()

  def reset(self):
    self.profile: ComfortProfile | None = None
    self.active = False
    self.follow_frames = 0
    self.remaining = 0
    self.coasted = False

  def update(self, profile: ComfortProfile | None, *, following, has_lead, can_coast):
    """Return whether to coast this cycle. Never wait to process a new lead."""
    if profile != self.profile:
      self.reset()
      self.profile = profile
    if profile is None:
      return False
    if following:
      self.follow_frames = min(self.follow_frames + 1, self.confirm_frames)
      self.remaining = 0
      self.active = False
      self.coasted = False
      return False

    if self.follow_frames >= self.confirm_frames:
      self.active = True
      self.remaining = round(profile.coast_time / self.dt)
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
    assert self.profile is not None
    if coasting:
      # Even the shortest pause must unwind the whole positive request.
      step = max(COAST_EASE_OFF * self.dt, previous / (self.remaining + 1))
      return max(0., previous - step)
    # Ramp out of mild coasting without carrying a braking request into a new follow.
    limit = previous + self.profile.accel_rise * self.dt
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


def get_follow_coast_profile(v_ego, v_cruise, coast_accel, leads, personality, *, low_speed, early,
                             comfort: ComfortProfile | None) -> tuple[float, float] | None:
  """Return a coasting cruise reference when approaching a moving lead with room to spare."""
  if (not leads or not coast_allowed(v_ego, coast_accel, low_speed=low_speed, early=comfort is not None and early) or
      not math.isfinite(v_cruise) or v_ego > v_cruise):
    return None

  safe_obstacle_distance = get_safe_obstacle_distance(v_ego, get_T_FOLLOW(personality))
  speed_drop = 0.0
  for lead in leads:
    min_gap = max(v_ego * MIN_HEADWAY,
                  safe_obstacle_distance - get_stopped_equivalence_factor(lead.vLead) + EXTRA_FOLLOW_GAP)
    if lead.dRel < min_gap:
      return None
    speed_drop = max(speed_drop, v_ego - lead.vLead - CLOSING_SPEED_DEADBAND)
    if comfort is not None:
      predicted_drop = anticipated_closing_speed(v_ego, lead) - COMFORT_CLOSING_DEADBAND
      if comfort != LONG_GAP:
        # Limit only the anticipatory adjustment to the speed lost while rolling
        # freely over the shorter interval. Measured closing speed still applies.
        predicted_drop = min(predicted_drop, -coast_accel * comfort.coast_time)
      speed_drop = max(speed_drop, predicted_drop)

  if speed_drop <= 0.0:
    return None
  return v_ego - min(speed_drop, MAX_APPROACH_SPEED_DROP), coast_accel
