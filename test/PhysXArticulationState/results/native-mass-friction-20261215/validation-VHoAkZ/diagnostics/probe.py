import csv,os,shlex,subprocess,sys,pathlib,math
from pathlib import Path
src=Path('src/BulletDynamics/Featherstone').resolve()
build=Path(sys.argv[1]).resolve()
run=Path(sys.argv[2]).resolve()
t=build/'test/PhysXArticulationState'
cfg=build/'src/BulletDynamics/CMakeFiles/BulletDynamics.dir/flags.make'
opts=[a for l in cfg.read_text().splitlines() if l.startswith('CXX_') for a in shlex.split(l.split('=',1)[1])]
objs=[]
def instrument(s,replace):
 path=src/('btPhysXArticulation'+s+'.cpp')
 o=run/(s+'.o')
 text=path.read_text()
 for old,new in replace:
  assert text.count(old)==1,old
  text=text.replace(old,new)
 target=run/path.name
 target.write_text('#include <stdio.h>\n#include <stdlib.h>\n#include <cstring>\n'+text)
 subprocess.run(['c++',*opts,'-I'+str(src),'-c',str(target),'-o',str(o)],check=True)
 objs.append(str(o))
instrument("Tgs",[('m_state.m_jointPosition[d] += m_state.m_jointVelocity[d] * dt;',r'''
const btScalar q0 = m_state.m_jointPosition[d], qd = m_state.m_jointVelocity[d];
btScalar q = q0 + qd * dt;
const char* variant = getenv("PROBE");
if (!strcmp(variant,"step")) q = float(q0)+float(qd)*float(dt);
if (!strcmp(variant,"once") && m_iteration+1 == m_step.m_positions) q = float(q);
if (!strcmp(variant,"round")) q = float(q);
if (!strcmp(variant,"increment")) q = q0 + float(qd)*float(dt);
m_state.m_jointPosition[d]=q;
fprintf(stderr,"position,%d,%.17g,%.17g,%.17g,%.17g\n",m_iteration,q0,qd,q,q-q0);''')])
instrument("Internal",[('const bool modernFriction = hasAxisFriction(p);','const btScalar start=speed; const bool modernFriction = hasAxisFriction(p);'), ('speed += friction * row.m_response;',r'''speed += friction * row.m_response;
fprintf(stderr,"solve,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",m_iteration,start,drive,friction,row.m_driveImpulse,row.m_frictionImpulse,speed,row.m_inverseResponse);''')])
app='Test_PhysXArticulationStateNative'
link=shlex.split((t/('CMakeFiles/'+app+'.dir/link.txt')).read_text())
link=[a for a in link if 'dependency-file' not in a]
link[link.index('-o')+1]=str(run/'probe')
subprocess.run([link[0],*objs,*link[1:]],cwd=t,check=True)
for var in ['base','increment','once','step','round']:
 file=run/(var+'.csv')
 with (run/(var+'.log')).open('w') as out, (run/(var+'.substeps')).open('w') as err:
  status=subprocess.run([str(run/'probe'),'three_friction',str(file)],cwd=t,env=dict(os.environ,PROBE=var),stdout=out,stderr=err).returncode
 if status:
  print('FAILED',status,var,(run/(var+'.log')).read_text()[-720:])
  continue
 with file.open() as fp:data=list(csv.DictReader(fp))
 def route(r):return [v for v in data if v['route']==r]
 a,c=route('full'),route('sdk')
 impulse=[math.fsum(float(v['wall_n']) for v in x)for x in [a,c]]
 print(var,'total',impulse,'error',abs(impulse[0]-impulse[1])/(1+impulse[1]),'q max',max(abs(float(x['q0'])-float(y['q0'])) for x,y in zip(a,c)),flush=True)

