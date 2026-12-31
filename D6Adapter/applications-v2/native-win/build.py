from pathlib import Path
import os,subprocess,sys
base=Path(__file__).resolve().parent
os.chdir(base)
zig=base/'tools/ziglang'
cmake=base/'tools/cmake/data/bin'
ninja=base/'tools/ninja-1.11.1.4.data/scripts'
os.environ.update(PATH=os.pathsep.join([str(x) for x in [zig,cmake,ninja]]+[os.environ['PATH']]),ZIG_GLOBAL_CACHE_DIR=str(base/'zig-global'),ZIG_LOCAL_CACHE_DIR=str(base/'zig-local'),TMP=str(base),TEMP=str(base))
out=base/'logs';out.mkdir(exist_ok=True)
import px
def run(cmd,tag):
 print(cmd,flush=True)
 log=out/('simd-'+tag+'.log')
 with log.open('wb') as f:
  result=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)
 if result.returncode:
  lines=log.read_text('utf-8','replace').splitlines()
  print('\n'.join([s for s in lines if 'error:' in s or 'undefined symbol' in s][:10] or lines[-12:]))
  sys.exit(result.returncode)
for tool in ('cmake','ninja'):run([tool,'--version'],tool)
run(['zig','version'],'zig')
for data in ('model.urdf','reference.tsv'):
 if not (base.parent/'frozen/model'/data).is_file():raise RuntimeError('Stage2 input missing: '+data)
run(['cmake','-G','Ninja','-S','.','-B','build-simd','-DD6_WIN_SIMD=ON','-DPHYSX_ROOT='+str(base/'private/abi'),'-DMICRODUCK_STAGE2_DATA_DIR='+str((base.parent/'frozen/model').resolve()),'-DCMAKE_BUILD_TYPE=Release','-DCMAKE_TOOLCHAIN_FILE='+str(base/'zig.cmake'),'-DCMAKE_C_FLAGS_RELEASE=-O2 -DNDEBUG','-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG'], 'configure')
run(['ninja','-C','build-simd','-j5','-k20',*sys.argv[1:]],'build')
