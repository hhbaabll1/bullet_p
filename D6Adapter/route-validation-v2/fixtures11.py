"""Recompile 15 existing loaded fixtures against both FP64 row policies.

Usage: python3 -B fixtures11.py /absolute/build /absolute/results [new-tag]
All generated C++ files stay under the new build tree. Solver options, loads,
iteration order and the original assertions are retained in each client.
"""
from pathlib import Path
import difflib
import hashlib
import json
import os
import re
import subprocess as sp
import sys

if not __debug__ or len(sys.argv) not in (3, 4):
    raise SystemExit("python3 -B fixtures11.py BUILD RESULTS [new-tag]")
os.umask(0o077)
base = Path('/home/ai/wangky/physics/D6Adapter')
w, r = (Path(arg).resolve(strict=True) for arg in sys.argv[1:3])
tag = sys.argv[3] if len(sys.argv) == 4 else 'fixtures'
if not re.fullmatch(r'[a-zA-Z0-9_-]+', tag) or w == r:
    raise SystemExit("invalid output roots or tag")
tree = w / 'final'
sdk = tree / 'install'
provider = sdk / 'lib/libD6Build.so.2'
src, out = w / tag, r / tag
src.mkdir()
out.mkdir()
build = src / 'bin'
policies = ('host64', 'mixed64')
modules = {
    'mode-one': ('transmission',),
    'interleaved': ('exchange', 'native', 'restart', 'seeds'),
    'tgs': ('joints',),
    'contact': ('friction', 'islands', 'routing'),
    'lifecycle': ('platform', 'rollback', 'coupling', 'feedback'),
}
cases = {k: base / (module+'-v2') / 'tests' / (k+'.cpp')
         for module, tests in modules.items() for k in tests}
cases.update({k: tree / (k+'.cpp') for k in ('tgs_native', 'tgs_exchange')})
assert len(cases) == 15
pgs = set(cases) - {'joints', 'routing', 'tgs_native', 'tgs_exchange'}
cache = {'islands', 'joints', 'routing', 'seeds', 'tgs_native', 'tgs_exchange', 'rollback', 'feedback'}
inputs = {}
patch = []
mapping = {}
tables = """D6KHostV2 k{};
D6JHostV2 fp11Joint{};
D6WHostV2 fp11Warm{};
D6ZHostV2 fp11Spatial{};"""
queries = """OK(api.extension(session,D6J_EXT_HOST,D6J_ABI_V2,sizeof fp11Joint,&fp11Joint));
    OK(api.extension(session,D6W_EXT_HOST,D6W_ABI_V2,sizeof fp11Warm,&fp11Warm));
    OK(api.extension(session,D6Z_EXT_HOST,D6Z_ABI_V2,sizeof fp11Spatial,&fp11Spatial));
    CHECK(fp11Spatial.scalar_bytes==8);
    OK(api.extension(session,D6K_EXT_HOST"""

def pin(p):
    path = p.resolve(strict=True)
    inputs[path] = hashlib.sha256(path.read_bytes()).hexdigest()

def adapt(key, file):
    pin(file)
    original = file.read_text()
    common = '#include "world_fixture.hpp"' in original
    header = key == 'fixture'
    text = '#include <d6z/host.h>\n' + original
    assert text.count('D6KHostV2 k{};') == int(not common), key
    assert text.count('OK(api.extension(session,D6K_EXT_HOST') == int(not header), key
    text = text.replace('D6KHostV2 k{};', tables)
    text = text.replace('OK(api.extension(session,D6K_EXT_HOST', queries)
    text, created = re.subn(r'\bk\.create\(([^;\n()]+?),0,&', r'fp11Joint.create(\1,0,FP11_POLICY,&', text)
    text, configured = re.subn(r'\b(?:cache|history|c)\.configure\(', 'fp11Warm.configure(', text)
    text, paired = re.subn(r'\b(?:phases|t)\.step\(([^;\n()]+)\)', r'fp11Spatial.step(\1,D6Z_RELATIVE64)', text)
    assert 'k.create(' not in text and (created or (common and 'create()' in text)), key
    assert bool(paired) == (key in pgs), (key, paired)
    assert bool(configured) == (key in cache), (key, configured)
    assert not re.search(r'\b(?:phases|t)\.step\(', text), key
    assert not re.search(r'\b(?:cache|history|c)\.configure\(', text), key
    for token in ('CHECK(', 'assert(', 'throw ', 'h.step(', 'host.step('):
        # The sole additional CHECK confirms the width of the loaded binding.
        assert text.count(token) == original.count(token) + int(token=='CHECK(' and not header), (key, token)
    (src / file.name).write_text(text)
    patch.extend(difflib.unified_diff(original.splitlines(True), text.splitlines(True),
                                      'a/'+file.name, 'b/'+file.name))
    mapping[key] = dict(source=str(file), common_fixture=common, direct_creation_sites=created,
                        warm_config_sites=configured, relative_step_sites=paired,
                        unchanged_host_steps=original.count('h.step(')+original.count('host.step('))

adapt('fixture', tree / 'world_fixture.hpp')
for key, source in cases.items():
    adapt(key, source)
for name in ('pgs_joints.hpp', 'tgs_joints.hpp', 'tgs_settings.hpp'):
    pin(base / 'examples' / name)
for lib in (provider, sdk / 'lib/libD6BuildHost_double.a', sdk / 'host/lib/double/libBulletDynamics.a'):
    pin(lib)
(out / 'fixtures.patch').write_text(''.join(patch))
(out / 'mapping.json').write_text(json.dumps(mapping, indent=2)+'\n')
(out / 'inputs.sha256').write_text(''.join(h+'  '+str(f)+'\n' for f, h in sorted(inputs.items())))
cmake = """cmake_minimum_required(VERSION 3.21)
project(FP11Fixtures LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
foreach(policy host64 mixed64)
  string(TOUPPER "${policy}" symbol)
  foreach(scene @SCENES@)
    set(client "${scene}_${policy}")
    add_executable(${client} ${scene}.cpp)
    target_compile_features(${client} PRIVATE cxx_std_17)
    target_compile_definitions(${client} PRIVATE FP11_POLICY=D6J_${symbol})
    target_compile_options(${client} PRIVATE -ffp-contract=off)
    target_link_libraries(${client} PRIVATE D6B::Host_double dl)
    target_include_directories(${client} PRIVATE "@EXAMPLES@")
  endforeach()
endforeach()
""".replace('@SCENES@', ' '.join(cases)).replace('@EXAMPLES@', str(base / 'examples'))
(src / 'CMakeLists.txt').write_text(cmake)
(out / 'CMakeLists.txt').write_text(cmake)
env = dict(os.environ, LC_ALL='C.UTF-8')
for key in ('CMAKE_PREFIX_PATH','D6Construction_DIR','LD_LIBRARY_PATH','LD_PRELOAD','CPATH','CPLUS_INCLUDE_PATH'):
    env.pop(key, None)
def run(argv, log=None):
    argv = list(map(str, argv))
    result = sp.run(argv, cwd=src, env=env, text=True, stdout=sp.PIPE, stderr=sp.PIPE, timeout=600)
    with (out / 'commands.jsonl').open('a') as f:
        print(json.dumps(dict(argv=argv, cwd=str(src), rc=result.returncode)), file=f)
    if log:
        (out / log).write_text(result.stdout + '\n' + result.stderr)
        if result.returncode:
            print(result.stdout[-1600:], result.stderr[-2800:], flush=True)
            result.check_returncode()
    return result

run(['cmake', '-S',src, '-B',build,'-DCMAKE_BUILD_TYPE=Release',
     '-DD6Construction_DIR='+str(sdk / 'lib/cmake/D6Construction'),
     '-DCMAKE_PREFIX_PATH='+str(sdk), '-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF',
     '-DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF'], 'configure.log')
run(['cmake','--build',build,'--parallel','8'], 'build.log')
(out / 'compile_commands.json').write_bytes((build / 'compile_commands.json').read_bytes())
data = {}
for name in cases:
    for policy in policies:
        k = name+'_'+policy
        result = run([build/k, provider, out/(k+'.csv')])
        data[k] = dict(rc=result.returncode, output=result.stdout.strip(), error=result.stderr.strip())
        print(k, result.returncode, data[k]['output'], data[k]['error'], flush=True)
        (out/'results.json').write_text(json.dumps(data, indent=2)+'\n')
for f,h in inputs.items():
    assert hashlib.sha256(f.read_bytes()).hexdigest() == h, f
assert len(data)==30
bad = [k for k,v in data.items() if v['rc'] or 'PASS' not in v['output'] or not (out/(k+'.csv')).is_file()]
if bad:
    raise SystemExit('failed fixture clients: '+', '.join(bad))
print('FP11 FIXTURES PASS clients=30 policies=2', flush=True)
