"""Comma 기기의 Params(C++ 빌드물)를 흉내 내는 순수 파이썬 대체물. params_keys.h에서 키·기본값을 읽는다."""
import re, sys, types, enum, os
ROOT = os.environ['OP_ROOT']
# 노트북(윈도우 폴더)처럼 심볼릭 링크(opendbc, msgq)가 없는 곳에서도 찾도록 경로를 더한다
for _sub in ('opendbc_repo', 'msgq_repo'):
    _p = os.path.join(ROOT, _sub)
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(1, _p)
txt = open(os.path.join(ROOT, 'openpilot/common/params_keys.h')).read()
KEYS = {}
for m in re.finditer(r'\{"(\w+)",\s*\{([^{}]*)\}\}', txt):
    parts = [p.strip() for p in m.group(2).split(',')]
    typ = next((p for p in parts if p in ('STRING', 'BOOL', 'INT', 'FLOAT', 'TIME', 'JSON', 'BYTES')), 'STRING')
    default = None
    dm = re.search(r'"((?:[^"\\]|\\.)*)"\s*$', m.group(2).strip())
    if dm: default = dm.group(1)
    KEYS[m.group(1)] = (typ, default)
class UnknownKeyName(Exception): pass
class ParamKeyFlag(enum.IntEnum):
    PERSISTENT = 1; CLEAR_ON_MANAGER_START = 2; CLEAR_ON_ONROAD_TRANSITION = 4; CLEAR_ON_OFFROAD_TRANSITION = 8; DEVELOPMENT_ONLY = 16; CLEAR_ON_IGNITION_ON = 32; ALL = 0xFFFFFFFF
class ParamKeyType(enum.IntEnum):
    STRING = 0; BOOL = 1; INT = 2; FLOAT = 3; TIME = 4; JSON = 5; BYTES = 6
STORE = {}
class Params:
    def __init__(self, d=None): pass
    def check_key(self, k): return k in KEYS
    def _chk(self, k):
        if k not in KEYS: raise UnknownKeyName(k)
    def get(self, k, block=False, return_default=False, encoding=None):
        self._chk(k); v = STORE.get(k, KEYS[k][1]); 
        if v is None: return None
        t = KEYS[k][0]
        try:
            if t == 'INT': return int(float(v))
            if t == 'FLOAT': return float(v)
            if t == 'BOOL': return str(v) in ('1', 'True', 'true')
        except Exception: return None
        return v
    def get_int(self, k, default=0):
        self._chk(k); v = STORE.get(k, KEYS[k][1])
        try: return int(float(v))
        except Exception: return default
    def get_float(self, k, default=0.0):
        self._chk(k); v = STORE.get(k, KEYS[k][1])
        try: return float(v)
        except Exception: return default
    def get_bool(self, k, default=False):
        self._chk(k); v = STORE.get(k, KEYS[k][1]); return str(v) in ('1', 'True', 'true')
    def put(self, k, v): self._chk(k); STORE[k] = v
    put_int = put_float = put_bool = put_nonblocking = put_bool_nonblocking = put
    def remove(self, k): STORE.pop(k, None)
    def all_keys(self): return [k.encode() for k in KEYS]
    def get_default_value(self, k): return KEYS[k][1]
    def get_type(self, k): return ParamKeyType[KEYS[k][0]]
    def get_param_path(self, k=''): return '/tmp/params/' + k
    def clear_all(self, *a): STORE.clear()
mod = types.ModuleType('openpilot.common.params_pyx')
mod.Params, mod.ParamKeyFlag, mod.ParamKeyType, mod.UnknownKeyName = Params, ParamKeyFlag, ParamKeyType, UnknownKeyName
sys.modules['openpilot.common.params_pyx'] = mod

# 기기에서 빌드되는 통신 모듈(msgq) 대체물: 이름만 제공
class _Dummy:
    def __init__(self, *a, **k): pass
    def __getattr__(self, n): return _Dummy()
    def __call__(self, *a, **k): return _Dummy()
class _AnyMod(types.ModuleType):
    def __getattr__(self, n):
        if n.startswith('__'): raise AttributeError(n)
        return _Dummy
for name in ('msgq.ipc_pyx', 'msgq.visionipc.visionipc_pyx'):
    sys.modules[name] = _AnyMod(name)
