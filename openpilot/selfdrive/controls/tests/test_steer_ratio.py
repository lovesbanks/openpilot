import ast
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib.steer_ratio import K9AutoSteerRatio, resolve_vehicle_model_steer_ratio
from openpilot.selfdrive.controls.lib.lateral_readiness import LateralStartupGate, lateral_vehicle_parameters


@pytest.mark.parametrize("invalid_rate", [-math.inf, math.nan, 0.0, 29.0, 201.0, math.inf])
def test_invalid_steer_ratio_rate_uses_full_live_ratio(invalid_rate):
  assert resolve_vehicle_model_steer_ratio(14.75, invalid_rate, 0.0) == pytest.approx(14.75)


@pytest.mark.parametrize(("rate", "expected"), [(30.0, 4.425), (80.0, 11.8), (100.0, 14.75), (200.0, 29.5)])
def test_valid_steer_ratio_rate_scales_live_ratio(rate, expected):
  assert resolve_vehicle_model_steer_ratio(14.75, rate, 0.0) == pytest.approx(expected)


def test_custom_steer_ratio_overrides_live_ratio_rate():
  assert resolve_vehicle_model_steer_ratio(14.75, 80.0, 150.0) == pytest.approx(15.0)


@pytest.mark.parametrize("invalid_custom", [-math.inf, math.nan, -10.0, 0.0, 10.0, math.inf])
def test_invalid_custom_ratio_uses_live_scaling(invalid_custom):
  assert resolve_vehicle_model_steer_ratio(14.75, 80.0, invalid_custom) == pytest.approx(11.8)


@pytest.mark.parametrize("is_vw_meb", [False, True])
def test_controlsd_applies_live_setting_changes_to_vehicle_model(is_vw_meb):
  # Execute the production state_control prefix through VM.update_params.
  # This covers the actual setting reads and wiring without hardware/IPC.
  path = Path(__file__).parents[1] / "controlsd.py"
  tree = ast.parse(path.read_text(encoding="utf-8"))
  controls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Controls")
  method = next(n for n in controls.body if isinstance(n, ast.FunctionDef) and n.name == "state_control")
  end = next(i for i, n in enumerate(method.body) if isinstance(n, ast.Expr)
             and isinstance(n.value, ast.Call) and ast.unparse(n.value.func) == "self.VM.update_params")
  method.body = method.body[:end + 1]
  module = ast.Module(body=[method], type_ignores=[])
  namespace = {"resolve_vehicle_model_steer_ratio": resolve_vehicle_model_steer_ratio,
               "lateral_vehicle_parameters": lateral_vehicle_parameters, "DT_CTRL": 0.01}
  exec(compile(module, str(path), "exec"), namespace)
  settings = {"CustomSR": 0.0, "SteerRatioRate": 100.0}
  live = SimpleNamespace(stiffnessFactor=0.69, steerRatio=14.97, valid=True, sensorValid=True,
                         posenetValid=True, angleOffsetDeg=0.0, roll=0.0)
  class Messages(dict):
    seen = {'liveParameters': True}

    def all_checks(self, _services):
      return True
  updates = []
  instance = SimpleNamespace(is_vw_meb=is_vw_meb,
                             lateral_startup=LateralStartupGate(ready=True),
                             CP=SimpleNamespace(steerRatio=15.0), k9_sr_high=100.0, k9_sr_auto=K9AutoSteerRatio(15.0), k9_sr_auto_on=False,
                             sm=Messages(carState=SimpleNamespace(vEgo=20.0), liveParameters=live),
                             params=SimpleNamespace(get_float=lambda key: settings[key]),
                             VM=SimpleNamespace(update_geometry=lambda ratio: None, update_params=lambda stiff, sr: updates.append((stiff, sr))))
  for custom, rate, learned, expected in [(0, 100, 14.97, 14.97), (159, 30, 14.97, 15.9),
                                         (200, 30, 14.97, 20.0), (0, 30, 14.97, 4.491),
                                         (0, 100, 15.1, 15.1), (0, 0, 15.1, 15.1)]:
    settings.update(CustomSR=custom, SteerRatioRate=rate)
    live.steerRatio = learned
    namespace["state_control"](instance)
    assert updates[-1] == pytest.approx((0.69, expected))


def test_k9_auto_steer_ratio():
  def settle(live, on=True, valid=True, init=14.5, a=None):
    a = a or K9AutoSteerRatio(init)
    prev = a.factor
    for _ in range(12000):                       # 2분
      f = a.update(0.01, on, live, valid)
      assert abs(f - prev) <= 0.0005 * 0.01 + 1e-12
      prev = f
    return f
  assert abs(settle(13.95) - 1.0) < 1e-9
  assert abs(settle(13.6) - 13.6 / 13.95) < 1e-6
  assert settle(12.0) == 0.97 and settle(16.0) == 1.02       # 좁은 범위 밖으로 안 나감
  assert settle(14.4) == settle(14.6) == 1.0                                 # 처음 값 그대로 = 아직 학습 전
  assert settle(13.6, on=False) == settle(13.6, valid=False) == settle(float("nan")) == settle(3.0) == 1.0
  a = K9AutoSteerRatio(14.5)
  settle(13.6, a=a)
  assert a.update(0.0, True, 13.6, True, 20 / 3.6) == 1.0     # 교차로 속도에서는 CustomSR 아래로 안 내림
  assert 13.6 / 13.95 < a.update(0.0, True, 13.6, True, 38 / 3.6) < 1.0
  assert settle(13.6, on=False, a=a) == 1.0                   # 끄면 CustomSR 그대로로 돌아감
