from types import SimpleNamespace

import pytest

from cereal import car
from openpilot.common.realtime import DT_MDL
from dragonpilot.selfdrive.controls.lib.lead_departure_alert import (
  PARAM_REFRESH_FRAMES,
  LeadDepartureAlert,
  LeadDepartureState,
)

TRIGGER_FRAMES = round(0.3 / DT_MDL)
FOLLOWUP_FRAMES = round(2.0 / DT_MDL)


class FakeParams:
  def __init__(self, enabled=True):
    self.enabled = enabled

  def get_bool(self, key):
    assert key == "dp_ui_lead_depart_alert"
    return self.enabled


def make_messages(*, moving=False, gas_pressed=False, controls_enabled=False, lead_status=True, lead_distance=5.0,
                  gear_shifter=car.CarState.GearShifter.drive):
  car_state = SimpleNamespace(
    standstill=not moving,
    vEgo=1.0 if moving else 0.0,
    gasPressed=gas_pressed,
    gearShifter=gear_shifter,
  )
  car_control = SimpleNamespace(enabled=controls_enabled)
  radar_state = SimpleNamespace(leadOne=SimpleNamespace(status=lead_status, dRel=lead_distance))
  return car_state, car_control, radar_state


def update(alert, count=1, *, inputs_valid=True, **kwargs):
  triggered = False
  for _ in range(count):
    triggered = alert.update(*make_messages(**kwargs), inputs_valid=inputs_valid) or triggered
  return triggered


def arm_alert(alert):
  update(alert, count=2, moving=True)
  update(alert, count=int(2.0 / DT_MDL) + int(1.0 / DT_MDL) + 2)
  assert alert.state == LeadDepartureState.ARMED


def test_lead_departure_keeps_first_chime_and_follows_up_only_once():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)

  assert not update(alert, count=TRIGGER_FRAMES - 1, lead_distance=6.1)
  assert alert.state == LeadDepartureState.ARMED
  assert update(alert, lead_distance=6.1)
  assert alert.state == LeadDepartureState.ALERTING
  assert not update(alert, count=FOLLOWUP_FRAMES - 1, lead_distance=12.0)
  assert update(alert, lead_distance=12.0)
  assert alert.state == LeadDepartureState.CONSUMED
  assert not update(alert, count=FOLLOWUP_FRAMES * 10, lead_distance=12.0)
  assert alert.trigger_timer == 0


def test_lead_departure_does_not_rearm_after_followup_while_stopped():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)
  assert update(alert, count=TRIGGER_FRAMES, lead_distance=6.1)
  assert update(alert, count=FOLLOWUP_FRAMES, lead_distance=6.1)

  assert not update(alert, count=TRIGGER_FRAMES, lead_distance=5.5)
  assert not update(alert, count=FOLLOWUP_FRAMES * 2, lead_distance=7.0)
  assert alert.state == LeadDepartureState.CONSUMED


@pytest.mark.parametrize("cancellation", [
  {"moving": True},
  {"gas_pressed": True},
  {"controls_enabled": True},
  {"gear_shifter": car.CarState.GearShifter.park},
  {"gear_shifter": car.CarState.GearShifter.reverse},
  {"gear_shifter": car.CarState.GearShifter.neutral},
  {"inputs_valid": False},
  {"lead_status": False},
  {"lead_distance": 0.0},
])
@pytest.mark.parametrize("frames", [TRIGGER_FRAMES - 1, TRIGGER_FRAMES + FOLLOWUP_FRAMES - 1, TRIGGER_FRAMES + FOLLOWUP_FRAMES])
def test_lead_departure_cancels_pending_and_active_alerts(cancellation, frames):
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)
  update(alert, count=frames, lead_distance=6.1)

  assert not update(alert, **{"lead_distance": 6.1, **cancellation})
  assert alert.state == LeadDepartureState.INACTIVE
  assert alert.trigger_timer == 0


def test_lead_departure_stops_when_distance_closes():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)
  assert update(alert, count=TRIGGER_FRAMES, lead_distance=6.1)

  assert not update(alert, lead_distance=5.5)
  assert alert.state == LeadDepartureState.ARMED
  assert not update(alert, count=TRIGGER_FRAMES - 1, lead_distance=6.1)
  assert update(alert, lead_distance=6.1)


def test_lead_departure_stops_when_setting_is_disabled():
  params = FakeParams()
  alert = LeadDepartureAlert(params)
  arm_alert(alert)
  assert update(alert, count=TRIGGER_FRAMES, lead_distance=6.1)

  params.enabled = False
  update(alert, count=PARAM_REFRESH_FRAMES, lead_distance=6.1)
  assert not update(alert, lead_distance=6.1)
  assert alert.state == LeadDepartureState.INACTIVE


def test_lead_departure_does_not_repeat_after_starting_to_follow():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)
  assert update(alert, count=TRIGGER_FRAMES, lead_distance=6.1)
  assert not update(alert, count=FOLLOWUP_FRAMES - 1, lead_distance=7.0)

  assert not update(alert, moving=True, lead_distance=7.0)
  assert not update(alert, count=FOLLOWUP_FRAMES * 2, moving=True, lead_distance=10.0)
  assert alert.state == LeadDepartureState.INACTIVE


def test_lead_departure_can_alert_at_next_stop():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)
  assert update(alert, count=TRIGGER_FRAMES, lead_distance=6.1)
  assert update(alert, count=FOLLOWUP_FRAMES, lead_distance=6.1)
  assert not update(alert, count=FOLLOWUP_FRAMES * 2, lead_distance=6.1)

  assert not update(alert, moving=True)
  arm_alert(alert)
  assert not update(alert, count=TRIGGER_FRAMES - 1, lead_distance=6.1)
  assert update(alert, lead_distance=6.1)
  assert not update(alert, count=FOLLOWUP_FRAMES - 1, lead_distance=6.1)
  assert update(alert, lead_distance=6.1)


def test_lead_departure_requires_enabled_disengaged_controls():
  disabled_alert = LeadDepartureAlert(FakeParams(enabled=False))
  update(disabled_alert, count=2, moving=True)
  update(disabled_alert, count=int(4.0 / DT_MDL))
  assert disabled_alert.state == LeadDepartureState.INACTIVE

  engaged_alert = LeadDepartureAlert(FakeParams())
  update(engaged_alert, count=2, moving=True)
  update(engaged_alert, count=int(4.0 / DT_MDL), controls_enabled=True)
  assert engaged_alert.state == LeadDepartureState.INACTIVE


def test_lead_departure_requires_drive_gear():
  alert = LeadDepartureAlert(FakeParams())
  update(alert, count=2, moving=True, gear_shifter=car.CarState.GearShifter.neutral)
  update(alert, count=int(4.0 / DT_MDL), gear_shifter=car.CarState.GearShifter.neutral)
  assert alert.state == LeadDepartureState.INACTIVE

  update(alert, count=int(4.0 / DT_MDL), gear_shifter=car.CarState.GearShifter.drive)
  assert alert.state == LeadDepartureState.ARMED

  update(alert, gear_shifter=car.CarState.GearShifter.reverse)
  assert alert.state == LeadDepartureState.INACTIVE


def test_lead_departure_requires_continuous_distance_change():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)

  short_pulse_frames = TRIGGER_FRAMES - 1
  assert not update(alert, count=short_pulse_frames, lead_distance=6.1)
  assert not update(alert, lead_distance=5.5)
  assert alert.state == LeadDepartureState.ARMED
  assert not update(alert, count=short_pulse_frames, lead_distance=6.1)
  assert update(alert, lead_distance=6.1)


def test_lead_departure_requires_more_than_one_meter():
  alert = LeadDepartureAlert(FakeParams())
  arm_alert(alert)

  assert not update(alert, count=TRIGGER_FRAMES * 2, lead_distance=6.0)
  assert alert.state == LeadDepartureState.ARMED
