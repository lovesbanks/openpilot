import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants, Plan


@pytest.fixture(scope='module')
def action_functions():
  # Execute the production numerical functions without initializing GPU or IPC.
  modeld = Path(__file__).parents[1] / 'modeld.py'
  helpers = modeld.parents[1] / 'controls/lib/drive_helpers.py'
  namespace = {
    'np': np, 'ModelConstants': ModelConstants, 'Plan': Plan,
    'log': SimpleNamespace(ModelDataV2=SimpleNamespace(Action=SimpleNamespace)),
    'DT_MDL': .05,
  }
  names = {'get_action_from_model', 'get_accel_from_plan', 'get_curvature_from_plan',
           'curv_from_psis', 'smooth_value', 'MIN_SPEED', 'LONG_SMOOTH_SECONDS', 'MIN_LAT_CONTROL_SPEED'}
  for source in (helpers, modeld):
    tree = ast.parse(source.read_text(encoding='utf8'))
    body = [node for node in tree.body if
            (isinstance(node, ast.FunctionDef) and node.name in names) or
            (isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in node.targets))]
    exec(compile(ast.Module(body=body, type_ignores=[]), str(source), 'exec'), namespace)
  return SimpleNamespace(**namespace)


def run_action(functions, speed, lateral_accel, smoothing=0.):
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  plan[0, :, Plan.VELOCITY][:, 0] = speed
  plan[0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = np.asarray(ModelConstants.T_IDXS) * .02
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = .02
  output = {'plan': plan}
  if lateral_accel is not None:
    output['action'] = np.array([[lateral_accel, -.2]])
  previous = SimpleNamespace(desiredCurvature=.007, desiredAcceleration=.1, desiredVelocity=2.)
  return functions.get_action_from_model(output, previous, .3, .4, speed, smoothing, .05)


@pytest.mark.parametrize('speed', [.301, .5, 1., 1.5, 2., 2.499, 2.5, 3., 10., 30.])
@pytest.mark.parametrize('lateral_accel', [-.1, 0., .1])
@pytest.mark.parametrize('smoothing', [0., .3])
def test_action_curvature_speed_floor(action_functions, speed, lateral_accel, smoothing):
  result = run_action(action_functions, speed, lateral_accel, smoothing)
  target = lateral_accel / max(2.5, speed)**2
  expected = action_functions.smooth_value(target, .007, smoothing)
  assert result.desiredCurvature == pytest.approx(expected)
  assert result.desiredAcceleration == pytest.approx(action_functions.smooth_value(-.2, .1, .3))
  assert result.desiredVelocity == pytest.approx(action_functions.smooth_value(speed, 2., .3))
  assert result.shouldStop is False


@pytest.mark.parametrize('speed', [0., .1, .3])
@pytest.mark.parametrize('lateral_accel', [None, -.1, .1])
def test_standstill_retains_previous_curvature(action_functions, speed, lateral_accel):
  result = run_action(action_functions, speed, lateral_accel)
  assert result.desiredCurvature == .007
  assert result.shouldStop == (speed < .05)


@pytest.mark.parametrize('speed', [.301, .5, 1., 2., 2.5, 10.])
def test_plan_only_model_keeps_existing_conversion(action_functions, speed):
  result = run_action(action_functions, speed, None)
  assert result.desiredCurvature == pytest.approx(.02 / max(1., speed))
  assert result.desiredAcceleration == pytest.approx(action_functions.smooth_value(0., .1, .3))


def test_curvature_is_continuous_at_floor(action_functions):
  before = run_action(action_functions, 2.5 - 1e-8, .1).desiredCurvature
  after = run_action(action_functions, 2.5 + 1e-8, .1).desiredCurvature
  assert abs(after - before) < 1e-9


# K9: K9LowSpeedTurnMin (저속 회전 최저 계산 속도)
@pytest.mark.parametrize('speed', [.301, 1., 1.39, 2., 2.499])
@pytest.mark.parametrize('lateral_accel', [-.3, .1, .3])
def test_k9_low_speed_floor_uses_real_speed(action_functions, speed, lateral_accel):
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  output = {'plan': plan, 'action': np.array([[lateral_accel, -.2]])}
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  result = action_functions.get_action_from_model(output, previous, .3, .4, speed, 0., .05, action_min_speed=1.0)
  assert result.desiredCurvature == pytest.approx(float(np.clip(lateral_accel / max(1.0, speed)**2, -.2, .2)))
  assert abs(result.desiredCurvature) <= .2


@pytest.mark.parametrize('speed', [2.5, 3., 10., 30.])
def test_k9_low_speed_floor_unchanged_above_9kph(action_functions, speed):
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  output = {'plan': plan, 'action': np.array([[.3, -.2]])}
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  a = action_functions.get_action_from_model(output, previous, .3, .4, speed, 0., .05, action_min_speed=1.0)
  b = action_functions.get_action_from_model(output, previous, .3, .4, speed, 0., .05)
  assert a.desiredCurvature == b.desiredCurvature == pytest.approx(.3 / speed**2)


# K9: K9LowSpeedPlanSteer (저속 회전은 경로 방식)
def _k9_plan_output(psi_rate, lateral_accel):
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  plan[0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = np.asarray(ModelConstants.T_IDXS) * psi_rate
  plan[0, :, Plan.ORIENTATION_RATE][:, 2] = psi_rate
  return {'plan': plan, 'action': np.array([[lateral_accel, -.2]])}


@pytest.mark.parametrize('speed', [.5, .83, 1.4, 2.5, 4.1])
def test_k9_plan_steer_used_below_threshold(action_functions, speed):
  # 모델 경로는 초당 0.1rad 회전, 행동값은 0(서행에서 실제로 관찰된 상황)
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  r = action_functions.get_action_from_model(_k9_plan_output(.1, 0.), previous, .3, .4, speed, 0., .05,
                                             action_min_speed=1.0, plan_steer_speed=15 / 3.6)
  assert r.desiredCurvature == pytest.approx(float(np.clip(.1 / speed, -.2, .2)), rel=1e-6)   # 곡률 = 회전율 / 속도
  off = action_functions.get_action_from_model(_k9_plan_output(.1, 0.), previous, .3, .4, speed, 0., .05, action_min_speed=1.0)
  assert off.desiredCurvature == pytest.approx(0.)


@pytest.mark.parametrize('speed', [7.0, 10., 30.])
def test_k9_plan_steer_unchanged_above_blend(action_functions, speed):
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  a = action_functions.get_action_from_model(_k9_plan_output(.1, .3), previous, .3, .4, speed, 0., .05,
                                             action_min_speed=1.0, plan_steer_speed=15 / 3.6)
  assert a.desiredCurvature == pytest.approx(.3 / speed**2)


def test_k9_plan_steer_blend_and_limit(action_functions):
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  v = 15 / 3.6 + 1.39                                   # 섞는 구간 한가운데
  r = action_functions.get_action_from_model(_k9_plan_output(.1, .3), previous, .3, .4, v, 0., .05, plan_steer_speed=15 / 3.6)
  assert r.desiredCurvature == pytest.approx(.5 * (.1 / v) + .5 * (.3 / v**2), rel=1e-3)
  big = action_functions.get_action_from_model(_k9_plan_output(2., 0.), previous, .3, .4, .6, 0., .05, plan_steer_speed=15 / 3.6)
  assert big.desiredCurvature == pytest.approx(.2)       # 핸들 끝 근처 곡률로 묶임


def test_k9_plan_steer_gain_scales_low_speed_only(action_functions):
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  lo = action_functions.get_action_from_model(_k9_plan_output(.1, 0.), previous, .3, .4, 2.0, 0., .05, plan_steer_speed=15 / 3.6, plan_steer_gain=.9)
  assert lo.desiredCurvature == pytest.approx(.9 * .1 / 2.0, rel=1e-6)
  hi = action_functions.get_action_from_model(_k9_plan_output(.1, .3), previous, .3, .4, 10., 0., .05, plan_steer_speed=15 / 3.6, plan_steer_gain=.9)
  assert hi.desiredCurvature == pytest.approx(.3 / 100.)


def test_k9_turn_early_winds_sooner_and_is_bounded(action_functions):
  """교차로 기억: 앞으로 더 굽는 경로면 더 꺾고(0.02까지), 반대쪽이거나 풀리는 중이면 그대로, 고속에서는 영향 없음."""
  previous = SimpleNamespace(desiredCurvature=.0, desiredAcceleration=.1, desiredVelocity=2.)
  T = np.asarray(ModelConstants.T_IDXS)

  def out(rate0, grow):
    o = _k9_plan_output(0., 0.)
    o['plan'][0, :, Plan.T_FROM_CURRENT_EULER][:, 2] = rate0 * T + .5 * grow * T**2
    o['plan'][0, :, Plan.ORIENTATION_RATE][:, 2] = rate0 + grow * T
    return o

  def k(o, early, v=3.0):
    return action_functions.get_action_from_model(o, previous, .3, .4, v, 0., .05, plan_steer_speed=15 / 3.6, turn_early=early).desiredCurvature
  for sg in (1., -1.):                                  # 오른쪽 +, 왼쪽 -
    entering, leaving = out(sg * .05, sg * .15), out(sg * .3, -sg * .15)
    assert 0. < sg * (k(entering, sg * .3) - k(entering, 0.)) <= .02 + 1e-9
    assert k(leaving, sg * .3) == pytest.approx(k(leaving, 0.))
    assert k(entering, -sg * .3) == pytest.approx(k(entering, 0.))
    assert k(entering, sg * .3, v=10.) == pytest.approx(k(entering, 0., v=10.))
