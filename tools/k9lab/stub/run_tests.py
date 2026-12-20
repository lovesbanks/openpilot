import os, sys
ROOT = os.environ['OP_ROOT']; sys.path.insert(0, ROOT); sys.path.insert(0, os.path.dirname(__file__))
import params_stub, pytest
os.chdir(ROOT)
sys.exit(pytest.main(['-q', '-x' if '--x' in sys.argv else '-q', '-p', 'no:cacheprovider', '--timeout=120', '-o', 'addopts=', '--tb=line', '-W', 'ignore'] + [a for a in sys.argv[1:] if a != '--x']))
