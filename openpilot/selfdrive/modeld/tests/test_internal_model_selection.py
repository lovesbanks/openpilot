import hashlib
from pathlib import Path

import pytest

from openpilot.common import big_model_catalog as catalog
from openpilot.selfdrive.modeld import internal_model, cheddar_model, cheddar_runtime


@pytest.fixture
def with_scarab_worker(monkeypatch):
  # K9: 분리 실행은 목록에서 뺐지만 코드는 남아 있어 시험에서만 넣어 확인
  monkeypatch.setitem(catalog.INTERNAL, 'scarab', 'Scarab')


def test_k9_choices_and_retired_scarab_worker(monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  assert list(catalog.INTERNAL) == ['cd210']
  with pytest.raises(ValueError):
    catalog.select_internal('scarab')
  catalog.atomic_json(tmp_path / 'internal-selection.json', {'selected': 'scarab'})  # 예전에 골라 둔 기기
  catalog.freeze_boot()
  assert catalog.internal_id() == catalog.internal_id(pending=True) == 'cd210'


def test_internal_default_is_cd210():
  path = Path(__file__).parents[1] / 'models/driving_supercombo.onnx'
  with path.open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == '962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548'  # K9: 기본 모델 파일 = Scarab(예전 k9-1.0.0과 같은 파일)


def test_internal_selection_is_independent_and_frozen(with_scarab_worker, monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'first')
  catalog.freeze_boot()
  catalog.select_internal('scarab')
  catalog.select('springbock')
  assert catalog.freeze_boot() == 'n16'
  assert catalog.internal_id() == 'cd210'
  monkeypatch.setattr(catalog, 'boot_id', lambda: 'second')
  assert catalog.freeze_boot() == 'springbock'
  assert catalog.internal_id() == 'scarab'
  catalog.select('light-speed-2')
  assert catalog.internal_id(pending=True) == 'scarab'
  with pytest.raises(ValueError):
    catalog.select_internal('../model')
  monkeypatch.setattr(cheddar_model, 'CheddarModelState', lambda w, h, path: (w, h, path))
  assert internal_model.load(1344, 760, None, enable_shadow=True) == (1344, 760, internal_model.ARTIFACT)
  catalog.select_internal('cd210')
  assert catalog.internal_id() == 'scarab'
  assert catalog.preferences()['selected'] == 'light-speed-2'


def test_bad_scarab_artifact_uses_cd210_for_rest_of_boot(with_scarab_worker, monkeypatch, tmp_path):
  monkeypatch.setenv('CARROT_BIG_MODEL_DIR', str(tmp_path))
  catalog.select('springbock')
  catalog.select_internal('scarab')
  catalog.freeze_boot()
  monkeypatch.setattr(internal_model, 'ARTIFACT', tmp_path / 'model.pkl')
  stamp = internal_model.ARTIFACT.with_suffix('.stamp')
  stamp.touch()

  def broken(*args):
    raise ValueError('bad checkpoint')
  monkeypatch.setattr(cheddar_model, 'CheddarModelState', broken)
  assert internal_model.load(1928, 1208, lambda *args, **kw: (args, kw), enable_shadow=False) == (
    (1928, 1208, False), {'enable_shadow': False})
  assert catalog.freeze_boot() == 'springbock'
  assert not stamp.exists()
  assert catalog.internal_id() == 'cd210'
  assert catalog.internal_id(pending=True) == 'scarab'


def test_scarab_bytes_match_worker():
  with (internal_model.ROOT / 'models/scarab.onnx').open('rb') as stream:
    assert hashlib.file_digest(stream, 'sha256').hexdigest() == cheddar_runtime.MODEL_SHA256
