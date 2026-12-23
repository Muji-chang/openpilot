import pytest
from cereal import car, log, messaging
from openpilot.selfdrive.controls.lib import longitudinal_planner as planner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc

Personality = log.LongitudinalPersonality
COAST_FLAGS = planner.DPFlags.EARLY_COAST | planner.DPFlags.LOW_SPEED_COAST
FLAGS = COAST_FLAGS | planner.DPFlags.COMFORT_FOLLOW
GAPS = [
  (Personality.aggressive, 1.25, .90, .7, .5),
  (Personality.standard, 1.45, .85, .6, .8),
  (Personality.relaxed, 1.75, .80, .5, 1.),
]


class PlannerInputs(dict):
  def all_checks(self, services):
    return True


@pytest.fixture
def follow(mocker):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, wheelbase=2.64, steerRatio=14.)
  mocker.patch.object(long_mpc, 'AcadosOcpSolverCython')
  mocker.patch.object(long_mpc.LongitudinalMpc, 'run')
  plan = planner.LongitudinalPlanner(cp, init_v=20.)
  sm = PlannerInputs()
  for service in ('carState', 'carControl', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'liveParameters'):
    sm[service] = getattr(messaging.new_message(service), service)
  sm['selfdriveState'].personality = Personality.relaxed
  sm['selfdriveState'].active = True
  sm['controlsState'].longControlState = planner.LongCtrlState.pid
  sm['carState'].vEgo = 20.
  sm['carState'].vCruise = 100.
  sm['carControl'].longActive = True
  sm['carControl'].orientationNED = [0., 0., 0.]
  sm['radarState'].leadOne = log.RadarState.LeadData.new_message(status=True, dRel=58., vLead=20., aLeadK=-.3, aLeadTau=1.5)
  return plan, sm


@pytest.mark.parametrize('personality', [p[0] for p in GAPS])
def test_comfort_anticipates_a_slowing_lead(follow, personality):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  for _ in range(6):
    plan.update(sm, FLAGS)
  assert plan.mpc._coast_follow_time >= long_mpc.COAST_CONFIRM_TIME
  coast_obstacles = plan.mpc.params[:, 2].copy()
  plan.update(sm, planner.DPFlags.LOW_SPEED_COAST | planner.DPFlags.COMFORT_FOLLOW)
  assert plan.mpc._coast_follow_time == 0.
  assert (coast_obstacles <= plan.mpc.params[:, 2]).all()
  assert (coast_obstacles < plan.mpc.params[:, 2]).any()


@pytest.mark.parametrize('personality', [p[0] for p in GAPS])
def test_comfort_off_preserves_original_low_speed_coasting(follow, personality):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  sm['radarState'].leadOne.vLead = 19.
  plan.update(sm, COAST_FLAGS)
  assert plan.mpc._coast_follow_time == 0.
  sm['carState'].vEgo = 10.
  sm['radarState'].leadOne.vLead = 9.
  sm['radarState'].leadOne.dRel = 32.
  plan.update(sm, COAST_FLAGS)
  assert plan.mpc._coast_follow_time > 0.


@pytest.mark.parametrize('personality,headway,cap,rise', [p[:4] for p in GAPS])
def test_only_positive_ramp_is_limited(follow, mocker, personality, headway, cap, rise):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  sm['radarState'].leadOne.aLeadK = 0.
  target = mocker.patch.object(planner, 'get_accel_from_plan', return_value=(1.5, False))
  plan.update(sm, FLAGS)
  assert plan.output_a_target == pytest.approx(rise * plan.dt)
  assert (plan.mpc.params[:, 4] == headway).all()
  for _ in range(45):
    plan.update(sm, FLAGS)
  assert plan.output_a_target == pytest.approx(cap * planner.get_max_accel(20.))
  target.return_value = (-1.5, False)
  plan.update(sm, FLAGS)
  assert plan.output_a_target == -1.5
  target.return_value = (-2.5, True)
  plan.update(sm, FLAGS)
  assert plan.output_a_target == -2.5 and plan.output_should_stop


@pytest.mark.parametrize('service,field,value', [
  ('carControl', 'longActive', False), ('carState', 'brakePressed', True), ('carState', 'gasPressed', True),
  ('carState', 'regenBraking', True), ('carState', 'vCruise', 60.), ('carState', 'vEgo', 4.),
  ('selfdriveState', 'active', False), ('leadOne', 'status', False), ('leadOne', 'vLead', 16.),
  ('controlsState', 'forceDecel', True), ('selfdriveState', 'experimentalMode', True),
  ('leadTwo', 'vLead', 0.), ('leadTwo', 'dRel', 8.), ('leadTwo', 'aLeadK', -2.),
])
def test_exit_comfort(follow, mocker, service, field, value):
  plan, sm = follow
  plan.update(sm, FLAGS)
  assert plan.mpc._coast_follow_time > 0.
  if service == 'leadTwo':
    sm['radarState'].leadTwo = sm['radarState'].leadOne
  obj = getattr(sm['radarState'], service) if service in ('leadOne', 'leadTwo') else sm[service]
  setattr(obj, field, value)
  weights = mocker.spy(plan.mpc, 'set_weights')
  plan.update(sm, FLAGS)
  assert not weights.call_args.kwargs['smooth_follow']
  assert plan.mpc._coast_follow_time == 0.


@pytest.fixture
def steady_follow(follow, mocker, request):
  plan, sm = follow
  sm['selfdriveState'].personality = getattr(request, 'param', Personality.relaxed)
  sm['radarState'].leadOne.aLeadK = 0.
  target = mocker.patch.object(planner, 'get_accel_from_plan', return_value=(0., False))
  for _ in range(round(.25 / plan.dt)):
    plan.update(sm, FLAGS)
  target.return_value = (1.5, False)
  return plan, sm, target


@pytest.mark.parametrize('steady_follow,headway,cap,rise,coast_time', GAPS, indirect=['steady_follow'])
def test_loss_coasts_then_recovers_by_gap(steady_follow, mocker, headway, cap, rise, coast_time):
  plan, sm, target = steady_follow
  sm['radarState'].leadOne.status = False
  mpc = mocker.spy(plan.mpc, 'update')
  for _ in range(round(coast_time / plan.dt)):
    plan.update(sm, FLAGS)
    assert mpc.call_args.args[1] == pytest.approx(20. - .3 * coast_time)
    assert (plan.mpc.params[:, 4] == headway).all()
    assert plan.output_a_target == 0.
  for i in range(1, 45):
    plan.update(sm, FLAGS)
    assert mpc.call_args.args[1] == pytest.approx(100. / 3.6)
    assert plan.output_a_target == pytest.approx(min(i * rise * plan.dt, cap * planner.get_max_accel(20.)))
  sm['carState'].vCruise = 81.
  for _ in range(12):
    plan.update(sm, FLAGS)
  assert plan.output_a_target == pytest.approx(cap * planner.get_max_accel(20.) * .5)
  target.return_value = (-2., True)
  plan.update(sm, FLAGS)
  assert plan.output_a_target == -2. and plan.output_should_stop
  assert not plan.cruise_recovery.active


def test_opening_gap_keeps_gentle_ramp_without_pause(steady_follow):
  plan, sm, _ = steady_follow
  sm['radarState'].leadOne.dRel = 80.
  sm['radarState'].leadOne.vLead = 29.
  for i in range(1, 45):
    plan.update(sm, FLAGS)
    assert plan.output_a_target == pytest.approx(min(i * .5 * plan.dt, .8 * planner.get_max_accel(20.)))


@pytest.mark.parametrize('steady_follow', [p[0] for p in GAPS], indirect=True)
@pytest.mark.parametrize('which', ['leadOne', 'leadTwo'])
def test_lead_during_pause_replans_immediately(steady_follow, mocker, which):
  plan, sm, target = steady_follow
  sm['radarState'].leadOne.status = False
  plan.update(sm, FLAGS)
  assert plan.cruise_recovery.remaining > 0
  lead = getattr(sm['radarState'], which)
  lead.status, lead.dRel, lead.vLead, lead.aLeadK = True, 18., 12., -2.
  target.return_value = (-3., False)
  mpc = mocker.spy(plan.mpc, 'update')
  plan.update(sm, FLAGS)
  assert mpc.call_args.args[1] == pytest.approx(100. / 3.6)
  assert not plan.cruise_recovery.active and plan.cruise_recovery.remaining == 0
  assert plan.output_a_target == -3.


@pytest.mark.parametrize('reason', ['gas', 'brake', 'decel', 'inactive', 'changed_mode', 'bad_data', 'fcw', 'stop', 'low_speed', 'overspeed'])
def test_recovery_cancels_without_resuming_stale_timer(steady_follow, mocker, reason):
  plan, sm, _ = steady_follow
  sm['radarState'].leadOne.status = False
  plan.update(sm, FLAGS)
  assert plan.cruise_recovery.remaining > 0
  if reason == 'bad_data':
    mocker.patch.object(sm, 'all_checks', return_value=False)
  elif reason == 'fcw':
    plan.fcw = True
  elif reason == 'stop':
    sm['modelV2'].action.shouldStop = True
  else:
    service, key, value = {
      'gas': ('carState', 'gasPressed', True), 'brake': ('carState', 'brakePressed', True),
      'inactive': ('carControl', 'longActive', False), 'decel': ('controlsState', 'forceDecel', True),
      'changed_mode': ('selfdriveState', 'personality', Personality.standard),
      'low_speed': ('carState', 'vEgo', 4.), 'overspeed': ('carState', 'vCruise', 60.),
    }[reason]
    setattr(sm[service], key, value)
  plan.update(sm, FLAGS)
  assert not plan.cruise_recovery.active and plan.cruise_recovery.remaining == 0


@pytest.mark.parametrize('speed,flags,expected', [
  (10., planner.DPFlags.LOW_SPEED_COAST, True), (10., planner.DPFlags.EARLY_COAST, False),
  (20., planner.DPFlags.LOW_SPEED_COAST, False), (20., planner.DPFlags.EARLY_COAST, True),
])
def test_loss_obeys_coasting_toggles(steady_follow, speed, flags, expected):
  plan, sm, _ = steady_follow
  sm['carState'].vEgo = speed
  sm['radarState'].leadOne.status = False
  plan.update(sm, flags | planner.DPFlags.COMFORT_FOLLOW)
  assert (plan.output_a_target == 0.) == expected


@pytest.mark.parametrize('personality', [p[0] for p in GAPS])
@pytest.mark.parametrize('flags', [FLAGS, COAST_FLAGS])
def test_no_pause_in_free_cruise_or_when_disabled(follow, mocker, personality, flags):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  sm['radarState'].leadOne.status = flags == COAST_FLAGS
  # Let the original acceleration ceiling settle from its startup value.
  for _ in range(40):
    plan.update(sm, flags)
  sm['radarState'].leadOne.status = False
  mocker.patch.object(planner, 'get_accel_from_plan', return_value=(1.5, False))
  plan.update(sm, flags)
  assert plan.output_a_target == pytest.approx(planner.get_max_accel(20.))


def test_coast_exit_limits_rise_from_negative_acceleration(steady_follow):
  plan, sm, target = steady_follow
  sm['radarState'].leadOne.status = False
  target.return_value = (-.04, False)
  for _ in range(round(1. / plan.dt)):
    plan.update(sm, FLAGS)
  target.return_value = (1., False)
  for i in range(1, 6):
    plan.update(sm, FLAGS)
    assert plan.output_a_target == pytest.approx(-.04 + i * .5 * plan.dt)


def test_braking_during_loss_has_priority(steady_follow):
  plan, sm, target = steady_follow
  sm['radarState'].leadOne.status = False
  target.return_value = (-2.5, False)
  plan.update(sm, FLAGS)
  assert plan.output_a_target == -2.5
  target.return_value = (-3., True)
  plan.update(sm, FLAGS)
  assert plan.output_a_target == -3. and plan.output_should_stop
  assert not plan.cruise_recovery.active


def test_near_set_speed_does_not_trigger_pause(steady_follow):
  plan, sm, _ = steady_follow
  sm['carState'].vCruise = 73.
  sm['radarState'].leadOne.status = False
  plan.update(sm, FLAGS)
  assert not plan.cruise_recovery.active


def test_short_detection_cannot_trigger_a_pause(follow, mocker):
  plan, sm = follow
  mocker.patch.object(planner, 'get_accel_from_plan', return_value=(.5, False))
  for _ in range(4):
    plan.update(sm, FLAGS)
  sm['radarState'].leadOne.status = False
  plan.update(sm, FLAGS)
  assert not plan.cruise_recovery.active and plan.output_a_target == .5


def test_coast_unwinds_existing_acceleration(steady_follow):
  plan, sm, _ = steady_follow
  for _ in range(30):
    plan.update(sm, FLAGS)
  assert plan.output_a_target > .7
  sm['radarState'].leadOne.status = False
  for _ in range(round(1. / plan.dt)):
    last = plan.output_a_target
    plan.update(sm, FLAGS)
    assert plan.output_a_target == pytest.approx(max(0., last - 1.2 * plan.dt))
  assert plan.output_a_target == 0.


def test_early_coast_release_respects_positive_rise(steady_follow):
  plan, sm, _ = steady_follow
  plan.output_a_target = -.001
  plan.update(sm, FLAGS)
  assert plan.output_a_target == pytest.approx(-.001 + .5 * plan.dt)


@pytest.mark.parametrize('steady_follow', [p[0] for p in GAPS], indirect=True)
def test_switch_off_and_on_does_not_resume_a_pause(steady_follow, mocker):
  plan, sm, _ = steady_follow
  sm['radarState'].leadOne.status = False
  plan.update(sm, FLAGS)
  assert plan.cruise_recovery.remaining > 0
  weights = mocker.spy(plan.mpc, 'set_weights')
  for flags in (COAST_FLAGS, FLAGS):
    plan.update(sm, flags)
    assert not plan.cruise_recovery.active and plan.cruise_recovery.remaining == 0
    assert not weights.call_args.kwargs['smooth_follow']
    assert plan.output_a_target > 0.


@pytest.mark.parametrize('personality,normal,smooth', [
  (Personality.aggressive, .5, .7), (Personality.standard, 1., 1.2), (Personality.relaxed, 1., 1.4),
])
def test_shorter_gaps_keep_braking_response(follow, mocker, personality, normal, smooth):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  lead = sm['radarState'].leadOne
  lead.dRel = 6. + 20. * long_mpc.get_T_FOLLOW(personality)
  lead.aLeadK = 0.
  weights = mocker.spy(plan.mpc, 'set_weights')
  plan.update(sm, FLAGS)
  assert weights.call_args.kwargs['smooth_follow']
  assert long_mpc.get_jerk_factor(personality, smooth_follow=True) == smooth
  lead.aLeadK = -.3
  plan.update(sm, FLAGS)
  assert weights.call_args.kwargs['smooth_follow'] == (personality == Personality.relaxed)
  plan.update(sm, COAST_FLAGS)
  assert not weights.call_args.kwargs['smooth_follow']
  assert long_mpc.get_jerk_factor(personality) == normal


@pytest.mark.parametrize('personality,seconds', [(p[0], p[4]) for p in GAPS])
def test_loss_from_positive_acceleration_releases_within_pause(follow, mocker, personality, seconds):
  plan, sm = follow
  sm['selfdriveState'].personality = personality
  sm['radarState'].leadOne.aLeadK = 0.
  mocker.patch.object(planner, 'get_accel_from_plan', return_value=(1.5, False))
  for _ in range(40):
    plan.update(sm, FLAGS)
  assert plan.output_a_target > .7
  sm['radarState'].leadOne.status = False
  for _ in range(round(seconds / plan.dt)):
    prev = plan.output_a_target
    plan.update(sm, FLAGS)
    assert 0. <= plan.output_a_target <= prev
  assert plan.output_a_target == 0.


def test_apm_uses_the_effective_personality(follow, mocker):
  plan, sm = follow
  sm['carState'].vEgo = 10.
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = 25., 10., 0.
  mocker.patch.object(planner, 'get_accel_from_plan', return_value=(1., False))
  plan.update(sm, FLAGS | planner.DPFlags.APM)
  assert plan.output_a_target == pytest.approx(.7 * plan.dt)
  assert (plan.mpc.params[:, 4] == 1.25).all()
  assert sm['selfdriveState'].personality == Personality.relaxed
