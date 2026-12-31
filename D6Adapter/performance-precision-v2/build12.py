"""Build additional installed-SDK clients from the original timing fixtures."""
import sys,shutil,subprocess as sp,hashlib,difflib
from pathlib import Path
if not __debug__:raise RuntimeError("assertions disabled")
w,r,sdk=[Path(x).resolve(strict=True) for x in sys.argv[1:]]
a=Path('/home/ai/wangky/physics/D6Adapter')
p=a/'performance-v2'
src=w/'precision'
out=r/'precision-build'
src.mkdir()
out.mkdir()
sp.run(['sha256sum','--quiet','-c','SOURCE.sha256'],cwd=p,check=True)
patch=[]
ext="""
static_assert(sizeof(btScalar)==8,"D6 double consumer");
D6JHostV2 fpJoint{};D6WHostV2 fpWarm{};D6VHostV2 fpMotion{};D6ZHostV2 fpSpace{};
unsigned choice=0,coord=0;
"""
def generate(name,old,changes):
    original=old.read_text()
    x='#include <d6z/host.h>\n'+original
    for key,val in changes:
        assert x.count(key)==1,key
        x=x.replace(key,val)
    patch.extend(difflib.unified_diff(original.splitlines(True),x.splitlines(True),str(old),name))
    (src/name).write_text(x)
def queries(session):
    return ''.join(f'    OK(api.extension({session},D6{tag}_EXT_HOST,D6{tag}_ABI_V2,sizeof {var},&{var}));\n' for tag,var in zip('JWVZ',('fpJoint','fpWarm','fpMotion','fpSpace')))
generate('chain.cpp',p/'cost/host.cpp',[
    ('H m=0,normal',ext+'H m=0,normal'),
    ('if(argc!=4)return 2;', '''if(argc!=6)return 2;
    choice=unsigned(std::stoi(argv[4]));coord=unsigned(std::stoi(argv[5]));
    expect(choice>=1 && choice<=3,"row policy");'''),
    ('run<Driver>(argv[1]',queries('advanced')+'    run<Driver>(argv[1]'),
    ('else OK(prepared.create(advanced,w,&q,sizeof q,0,j+i));','else OK(fpJoint.create(advanced,w,&q,sizeof q,0,choice,j+i));'),
    ('OK(cache.configure(', 'OK(fpWarm.configure('),
    ('else if(phase)OK(phases.step(w,&options,sizeof options,&step,sizeof step));',
     '''else if(phase){
            if(coord)OK(fpSpace.step(w,&options,sizeof options,&step,sizeof step,coord==1?D6Z_RELATIVE64:D6Z_GRID32));
            else OK(fpMotion.step(w,&options,sizeof options,&step,sizeof step));
        }'''),
    ('if(phase){\n                D6TTraceV2', '''D6JInfoV2 jinfo{};OK(fpJoint.info(w,j[i],&jinfo,sizeof jinfo));
            expect(jinfo.host_bytes==8 && jinfo.policy==choice && jinfo.backend==info.backend,"row policy");
            if(coord){
                D6ZInfoV2 z{};OK(fpSpace.read(w,j[i],&z,sizeof z));
                expect(z.completed==pre+frames && z.mode==(coord==1?D6Z_RELATIVE64:D6Z_GRID32),"coordinates");
            }
            if(phase){
                D6VTraceV2 v{};OK(fpMotion.read(w,j[i],&v,sizeof v));
                expect(v.paired.phase.completed==pre+frames,"continuous driver");
                D6TTraceV2'''),
    ('D6CReportV2 c{};', '''D6WTraceV2 wt{};OK(fpWarm.read(w,j[i],&wt,sizeof wt));
                expect(wt.policy==choice && wt.count==1 && wt.cache_bytes==(choice==1?4u:8u),"cache precision");
                D6CReportV2 c{};''')
])
generate('shared.cpp',p/'routes/fixture.cpp',[
    ('H module=0,session=0;',ext+'unsigned pos=0,vel=0;\nH module=0,session=0;'),
    ('REQUIRE(argc==5);','''REQUIRE(argc==8);
    choice=unsigned(std::stoi(argv[5]));coord=unsigned(std::stoi(argv[6]));
    pos=unsigned(std::stoi(argv[7]));vel=pos/2;
    REQUIRE(choice<=3 && coord<=1 && pos>=4 && pos<=128);'''),
    ('OK(api.extension(session,D6T_EXT_HOST',queries('session')+'    OK(api.extension(session,D6T_EXT_HOST'),
    ('si.m_numIterations=6','si.m_numIterations=int(pos+vel)'),
    ('w.setTgsIterations(4,2)','w.setTgsIterations(pos,vel)'),
    ('sizeof opt,4,2,','sizeof opt,pos,vel,'),
    ('stats.overlap==(coupled?6:0)','stats.overlap==(coupled?int(pos+vel):0)'),
    ('tr.position_iterations==4 && tr.velocity_iterations==2','tr.position_iterations==pos && tr.velocity_iterations==vel'),
    ('OK(prepared.create(session,world,&d,sizeof d,0,&r.j));','''if(choice)OK(fpJoint.create(session,world,&d,sizeof d,0,choice,&r.j));
            else OK(prepared.create(session,world,&d,sizeof d,0,&r.j));'''),
    ('if(policy)result=int(policy==Single?host.step(world,&step,sizeof step):phases.step(world,&opt,sizeof opt,&step,sizeof step));',
        '''if(policy){
            if(policy==Single)result=int(host.step(world,&step,sizeof step));
            else if(!choice)result=int(phases.step(world,&opt,sizeof opt,&step,sizeof step));
            else if(!coord)result=int(fpMotion.step(world,&opt,sizeof opt,&step,sizeof step));
            else result=int(fpSpace.step(world,&opt,sizeof opt,&step,sizeof step,D6Z_RELATIVE64));
        }'''),
    ('force=info.force[1][0];','''force=info.force[1][0];
                if(choice && frame==Frames-1){
                    D6JInfoV2 jinfo{};OK(fpJoint.info(world,r.j,&jinfo,sizeof jinfo));
                    REQUIRE(jinfo.host_bytes==8 && jinfo.policy==choice && jinfo.backend==info.backend);
                    if(policy>1){
                        D6VTraceV2 v{};OK(fpMotion.read(world,r.j,&v,sizeof v));
                        REQUIRE(v.paired.phase.completed==Frames);
                    }
                    if(coord){
                        D6ZInfoV2 z{};OK(fpSpace.read(world,r.j,&z,sizeof z));
                        REQUIRE(z.completed==Frames && z.mode==D6Z_RELATIVE64);
                    }
                }''')
])
(src/'CMakeLists.txt').write_text("""cmake_minimum_required(VERSION 3.21)
project(PrecisionClients LANGUAGES CXX)
find_package(D6Construction 2 CONFIG REQUIRED)
foreach(case chain shared)
  add_executable(${case} ${case}.cpp)
  target_compile_features(${case} PRIVATE cxx_std_17)
  target_compile_options(${case} PRIVATE -ffp-contract=off)
  target_link_libraries(${case} PRIVATE D6B::Host_double dl)
  target_include_directories(${case} PRIVATE "/home/ai/wangky/physics/D6Adapter/tests")
endforeach()
target_compile_definitions(shared PRIVATE CLIENT)
""")
shutil.copyfile(p/'cost/trial.hpp',src/'trial.hpp')
(out/'bindings.patch').write_text(''.join(patch))
for f in src.iterdir():shutil.copy2(f,out)
with (out/'build.log').open('w') as log:
    for cmd in [['cmake','-S','.', '-B','bin','-DCMAKE_BUILD_TYPE=Release','-DCMAKE_EXPORT_COMPILE_COMMANDS=ON','-DCMAKE_PREFIX_PATH='+str(sdk)],
                ['cmake','--build','bin','--parallel','2']]:
        sp.run(cmd,check=True,cwd=src,stdout=log,stderr=sp.STDOUT)
shutil.copy2(src/'bin/compile_commands.json',out)
inputs=[src/'bin/chain',src/'bin/shared',sdk/'lib/libD6BuildHost_double.a',sdk/'lib/libD6Build.so.2',sdk/'host/lib/double/libBulletDynamics.a',p/'cost/host.cpp',p/'cost/trial.hpp',p/'routes/fixture.cpp',a/'tests/cost_common.hpp']
(out/'inputs.sha256').write_text(''.join(hashlib.sha256(z.read_bytes()).hexdigest()+'  '+str(z)+'\n' for z in inputs))
