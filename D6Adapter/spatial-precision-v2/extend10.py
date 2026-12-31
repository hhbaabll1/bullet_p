"""Generate a spatial-precision extension only inside an isolated build tree."""
from pathlib import Path
import sys,hashlib,shutil,difflib
w=Path(sys.argv[1]).resolve()
src=Path(__file__).resolve().parent

g=w/'precision'
v=w/'mapping/base/overlay'
q=w/'overlay/src/BulletDynamics/ConstraintSolver'
(g/'include/d6z').mkdir()
shutil.copy(src/'host.h',g/'include/d6z')
delta=[]
def edit(path,items):
    p=path if isinstance(path,Path) else v/path
    assert p.resolve().is_relative_to(w)
    old=x=p.read_text()
    for key,repl in items:
        if isinstance(key,tuple):key=x[x.index(key[0]):x.index(key[1],x.index(key[0]))]
        if x.count(key)!=1:raise ValueError((p,key,x.count(key)))
        x=x.replace(key,repl)
    label=str(p.relative_to(w))
    delta.extend(difflib.unified_diff(old.splitlines(True),x.splitlines(True),'a/'+label,'b/'+label))
    p.write_text(x)


edit(q/'btBackendPreparation.h',[
 ('    bool ordered=false,continuous=false;','''    bool ordered=false,continuous=false;
    unsigned spatial=0,ordinal=0;''')])
runtime=w/'runtime/include/BulletDynamics/ConstraintSolver/btBackendPreparation.h'
assert runtime.resolve().is_relative_to(w) and runtime.is_file()
shutil.copyfile(q/'btBackendPreparation.h',runtime)
edit('v1/src/state.hpp',[
 ('#include <d6v/host.h>','#include <d6z/host.h>'),
 ('    bool continuous=false;', '''    bool continuous=false;
    mutable std::unique_ptr<D6ZInfoV2> spatial;
    bool relativeBuild() const {
        auto* p=btTwo::get(world);
        return p && p->spatial==D6Z_RELATIVE64 && jPolicy && sweeps>=0;
    }'''),
 ('rawValid=repeatable;\n        rawMode=', 'rawValid=repeatable && !relativeBuild();\n        rawMode=')])
edit('v2/src/internal.hpp',[('D6Status vTable(', 'D6Status zTable(uint32_t,void*);\nD6Status vTable(')])
edit('v2/src/core.cpp',[
 ('#include <d6v/host.h>','#include <d6z/host.h>'),
 ('if(id==D6V_EXT_HOST)', 'if(id==D6Z_EXT_HOST)return zTable(n,out);\n        if(id==D6V_EXT_HOST)')])
edit('v2/src/host.cpp',[
 ('#include <d6v/host.h>','#include <d6z/host.h>'),
 ('bool ordered,bool continuous=false){','bool ordered,bool continuous=false,unsigned spatial=0){'),
 ('plan.ordered=ordered;', 'plan.spatial=spatial;plan.ordered=ordered;'),
 ('if(!s.jPolicy || (s.common', '''if(spatial && s.jPolicy!=D6J_MIXED64 && s.jPolicy!=D6J_HOST64)return D6_UNSUPPORTED;
                    if(!s.jPolicy || (s.common'''),
 ('plan.stage.clear();plan.motion.clear();','plan.ordinal=0;plan.stage.clear();plan.motion.clear();'),
 ('D6Status continuousStep(H w,','''D6Status spatialStep(H w,const D6TOptionsV2* opt,uint32_t bytes,const D6XStepV2* tick,uint32_t size,uint32_t mode){
    if(mode!=D6Z_GRID32 && mode!=D6Z_RELATIVE64)return D6_INVALID;
    if(auto rc=check(opt,bytes))return rc;
    if(sizeof(btScalar)!=8 || (mode==D6Z_GRID32 &&
       (opt->flags&(D6T_NATIVE|D6T_INTERLEAVED|D6T_CONTACTS))))return D6_UNSUPPORTED;
    return runPhases(w,opt,bytes,tick,size,true,true,mode);
}
D6Status spatialRead(H w,H j,D6ZInfoV2* out,uint32_t n){
    return publish(out,n,[&](D6ZInfoV2& v){
        return accessJoint(w,j,[&](Context&,Owned& e)->D6Status{
            const auto& s=Access::state(e.joint);
            if(!s.continuous || !s.spatial || !s.spatial->mode)return D6X_NO_SAMPLE;
            D6TTraceV2 phase{};
            if(auto rc=e.joint.phaseSample(phase))return rc;
            v=*s.spatial;v.completed=phase.completed;
            return D6_OK;
        });
    });
}
D6Status continuousStep(H w,'''),
 ('D6Status vTable(uint32_t n,void* out){','''D6Status zTable(uint32_t n,void* out){
    if(!out)return D6_INVALID;
    if(n!=sizeof(D6ZHostV2))return D6_BUFFER_SIZE;
    const D6ZHostV2 v{D6Z_ABI_V2,n,sizeof(btScalar),sizeof(D6ZInfoV2),spatialStep,spatialRead};
    std::memcpy(out,&v,n);return D6_OK;
}
D6Status vTable(uint32_t n,void* out){''')])
edit('v1/src/advanced.cpp',[
 ('D6Status Joint::State::build(', (src/'relative.inc').read_text()+'\nD6Status Joint::State::build('),
 ('    auto rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,reuse?&batch:nullptr);\n    if (rc!=D6_OK) return rc;', '''    auto* driver=btTwo::get(world);
    const bool local=route==Backend::PGS && relativeBuild();
    D6Status rc;
    if(local){
        PairGeometry geometry(ends,x);
        D6BatchV1 centered;
        if((rc=geometry.source(session,x,centered)))return rc;
        rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,&centered);
        if(rc)return rc;
        b=geometry.p[1];a=b+geometry.correction(x,next.active.locked);
        offset=geometry.arm(0);
    }else{
        rc=detail::scaled(session,x,rows,cap,mass,offset,a,b,metric,next,reuse?&batch:nullptr);
        if(rc)return rc;
    }
    if(simulation && driver && driver->spatial){
        if(!spatial)spatial.reset(new D6ZInfoV2);
        auto& z=*spatial;z=D6ZInfoV2{};
        z.version=D6Z_ABI_V2;z.size=sizeof z;z.mode=driver->spatial;
        z.position_bytes=local?8:4;z.order=UINT32_MAX;
        z.source_count=next.source.count;z.active_count=next.active.count;
        PairGeometry geometry(ends,x);
        for(int i=0;i<3;++i){
            z.gap[i]=geometry.gap[i];
            for(int k=0;k<2;++k)z.arm[k][i]=geometry.arm(k)[i];
        }
        for(unsigned i=0;i<z.source_count;++i)z.error[i]=next.source.rows[i].geometric_error;
    }else if(simulation && spatial)spatial->mode=0;'''),
 ('(pair && pair->continuous && btTwo::width(*pair,ends[1].body)==4?1u<<25:0u);','(pair && pair->continuous && btTwo::width(*pair,ends[1].body)==4?1u<<25:0u)|\n        (pair?pair->spatial<<22:0u);')])
edit('v1/src/world.cpp',[
 ('        const btVector3 armA=cb-vec(s.latest.body[0].p),armB=cb-vec(s.latest.body[1].p);','''        auto arm=[&](int k){
            if(!s.relativeBuild())return cb-vec(s.latest.body[k].p);
            const auto* v=s.spatial->arm[k];return btVector3(v[0],v[1],v[2]);
        };
        const btVector3 armA=arm(0),armB=arm(1);'''),
 ('        out.ready=false;\n        auto reject=', '''        out.ready=false;
        if(!i && s.spatial && s.spatial->mode)
            if(auto* step=btTwo::get(s.world))s.spatial->order=step->ordinal++;
        auto reject=''')])
# GRID32 uses the existing predictor staging and host orientation. It never
# touches unrelated dynamic bodies. Source mode (width=4) is unchanged.
edit(q.parent/'Dynamics/btPhysXTgsDynamicsWorld.cpp',[
 ('                bool needsSource=false;', '''                const bool grid=paired->spatial==2;
                bool needsSource=grid;'''),
 ('btTwo::width(*paired,b)!=4 || !paired->motion.count(b)', '''(!grid && btTwo::width(*paired,b)!=4) || !paired->motion.count(b) ||
                           (grid && !paired->cuts.count(b))'''),
 ('                        double state[12],velocity[6],out[12];','''                        if(grid){
                            btTransform pred;
                            b->predictIntegratedTransform(dt,pred);
                            for(int axis=0;axis<3;++axis){
                                const float p=float(b->getCenterOfMassPosition()[axis]);
                                const float u=float(b->getLinearVelocity()[axis]);
                                volatile float delta=u*float(dt);
                                const float end=p+delta;
                                if(!std::isfinite(end))btHook::fail("invalid GRID32 predictor");
                                pred.getOrigin()[axis]=end;
                            }
                            sourceBodies.push_back(b);predictions.push_back(pred);
                            continue;
                        }
                        double state[12],velocity[6],out[12];''')])
(w/'spatial.patch').write_text(''.join(delta))
