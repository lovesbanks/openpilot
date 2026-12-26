from openpilot.selfdrive.carrot import k9_presets as kp


class FakeParams:
  def __init__(self, store, known=None):
    self.s = dict(store); self.known = known
  def check_key(self, k): return self.known is None or k in self.known
  def get_int(self, k): return int(self.s.get(k, 0))
  def put_int(self, k, v): self.s[k] = int(v)
  def get_bool(self, k): return bool(self.s.get(k, False))
  def put_bool(self, k, v): self.s[k] = bool(v)
  def get(self, k): return self.s.get(k)
  def put(self, k, v): self.s[k] = v


def test_applies_once_and_keeps_later_manual_changes():
  p = FakeParams({"K9PresetVersion": 0, "CustomSteerMax": 409, "K9EdgeAvoidMode": 1, "K9NooMode": 2})
  changed = kp.apply_k9_presets(p)
  assert ("CustomSteerMax", 409, 450) in changed and ("K9EdgeAvoidMode", 1, 2) in changed
  assert ("K9NooMode", 2, 0) in changed                    # 묶음 47(12-26): 스스로 옮기는 기능 끔
  assert p.s["K9PresetVersion"] == kp.PRESETS[-1][0]
  p.s["CustomSteerMax"] = 409                               # 진욱님이 메뉴에서 되돌림
  p.s["AutoTurnControlSpeedTurn"] = 0
  assert kp.apply_k9_presets(p) == [] and p.s["CustomSteerMax"] == 409 and p.s["AutoTurnControlSpeedTurn"] == 0


def test_skips_keys_missing_on_this_branch():
  p = FakeParams({"K9PresetVersion": 0}, known={"K9PresetVersion", "CustomSteerMax"})
  changed = kp.apply_k9_presets(p)
  assert {c[0] for c in changed} == {"CustomSteerMax"} and "K9LowSpeedTurnMin" not in p.s
  assert p.s["CustomSteerMax"] == 409          # 묶음 1(450) 뒤 묶음 11이 409로 되돌림


def test_preset_keys_exist_in_params_keys():
  import os
  root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))))
  txt = open(os.path.join(root, 'openpilot/common/params_keys.h')).read()
  assert '{"K9PresetVersion",' in txt
  missing = [k for _, v in kp.PRESETS for k in v if k not in ("K9CurveLearnSeed", "K9ExitMemSeed", "K9NooMoveSeed") and f'{{"{k}",' not in txt]
  assert missing in ([], ["K9LowSpeedTurnMin"])             # k9(기존 모델) 브랜치에는 저속 회전 항목이 없음


def test_bool_values_use_bool_api_and_manual_values_are_recorded():
  p = FakeParams({"K9PresetVersion": 0, "ModelPathIndicator": False, "AutoBlinkerControl": 1})
  changed = kp.apply_k9_presets(p)
  assert ("ModelPathIndicator", False, True) in changed and p.s["ModelPathIndicator"] is True
  assert all(c[0] != "AutoBlinkerControl" for c in changed)
  v = dict(kp.PRESETS[0][1])
  assert (v["K9AtcForkStartDist"], v["K9HighwayRampMin"], v["AutoTurnControlHighwaySpeed"]) == (700, 68, 80)


def test_bundle_2_applies_on_top_of_bundle_1():
  p = FakeParams({"K9PresetVersion": 1, "CustomSteerMax": 409, "AutoTurnControlSpeedTurn": 0, "K9AtcTurnStartDist": 0})
  changed = kp.apply_k9_presets(p)
  assert {"AutoTurnControlSpeedTurn", "K9AtcTurnStartDist"} <= {c[0] for c in changed}
  assert (p.s["AutoTurnControlSpeedTurn"], p.s["K9AtcTurnStartDist"], p.s["CustomSteerMax"], p.s["K9PresetVersion"]) == (13, 0, 409, kp.PRESETS[-1][0])   # 묶음 47에서 회전 전 차로 옮기기 끔


def test_bundle_3_accel_and_comfort_brake():
  p = FakeParams({"K9PresetVersion": 2, "CruiseMaxVals0": 180, "CruiseMaxVals3": 95, "CruiseMaxVals4": 80, "ComfortBrake": 220})
  kp.apply_k9_presets(p)
  assert (p.s["CruiseMaxVals0"], p.s["CruiseMaxVals1"], p.s["CruiseMaxVals2"], p.s["CruiseMaxVals3"], p.s["CruiseMaxVals4"], p.s["ComfortBrake"]) == (130, 110, 90, 75, 80, 200)


def test_preset_values_within_menu_range():
  import json, os
  root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))))
  items = {i["name"]: i for i in json.load(open(os.path.join(root, 'openpilot/selfdrive/carrot_settings.json'), encoding='utf-8'))["params"] if "name" in i}
  for _, values in kp.PRESETS:
    for k, v in values.items():
      if k in items and not isinstance(v, bool) and "min" in items[k] and "max" in items[k]:
        assert items[k]["min"] <= v <= items[k]["max"], (k, v)


def test_bundle_9_seeds_curve_learning_without_touching_existing_data():
  import json
  from openpilot.selfdrive.carrot.k9_curve_learn import CurveLearner
  car = json.dumps({"100-150": [0.99, 1.17], "b150-250": [1.5]})
  p = FakeParams({"K9PresetVersion": 8, "K9CurveLearnData": car})
  changed = kp.apply_k9_presets(p)
  data = json.loads(p.s["K9CurveLearnData"])
  assert ("K9CurveLearnSeed", "", "seeded") in changed and p.s["K9PresetVersion"] == kp.PRESETS[-1][0]
  assert data["100-150"] == [0.99, 1.17] and data["b150-250"] == [1.5]        # 차에 있던 자료는 그대로
  assert data["b100-150"] == [0.99, 1.17, 1.24, 1.7] and data["b60-100"] == [1.05, 2.93]
  learner = CurveLearner(p.s["K9CurveLearnData"]); learner.base = 1.58
  assert learner.budget(1 / 120) is None                                      # 4건이라 아직 적용 안 됨
  learner.bound[2].append(1.1)
  assert abs(learner.budget(1 / 120) - 0.85 * 1.58) < 1e-6                    # 5건째부터 적용, 낮추는 폭은 15%까지
  assert kp.apply_k9_presets(p) == []                                         # 두 번 넣지 않음


def test_bundle_10_seeds_exit_memory_and_keeps_car_entries():
  import json
  car = json.dumps([{"lat": 34.98753, "lon": 127.512558, "hdg": 101.0, "side": "R", "dist": 100.0, "n": 1}])
  p = FakeParams({"K9PresetVersion": 9, "K9ExitMemData": car, "K9ExitHugMode": 1})
  changed = kp.apply_k9_presets(p)
  data = json.loads(p.s["K9ExitMemData"])
  assert ("K9ExitHugMode", 1, 2) in changed and ("K9ExitMemSeed", "", "seeded") in changed
  assert len(data) == 4 and data[0]["dist"] == 100.0                           # 차에 있던 곳은 그대로, 새 3곳만 추가
  assert kp.apply_k9_presets(p) == []


def test_bundle_17_seeds_noo_moves_and_keeps_car_entries():
  import json
  from openpilot.selfdrive.carrot.k9_noo_moves import NooMoves
  car = json.dumps([{"lat": 34.925003, "lon": 127.554115, "hdg": 36.2, "side": "R", "dist": 500.0, "n": 3}])
  p = FakeParams({"K9PresetVersion": 16, "K9NooMoveData": car})
  changed = kp.apply_k9_presets(p)
  data = json.loads(p.s["K9NooMoveData"])
  assert ("K9NooMoveSeed", "", "seeded") in changed and p.s["K9PresetVersion"] == kp.PRESETS[-1][0]
  assert data[0]["dist"] == 500.0 and data[0]["n"] == 3 and len(data) == 7   # 차에 있던 곳은 그대로(같은 곳 씨앗은 빠짐)
  m = NooMoves(p.s["K9NooMoveData"])
  assert m.here(34.800964, 127.644402, 102.0, 'R', 450.0) > 0                  # 000001fc-64 진출(진욱님 404m)
  assert kp.apply_k9_presets(p) == []
