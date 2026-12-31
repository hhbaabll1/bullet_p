// Exercise 3D motion, an absolute world anchor update, and rotations.
#define main far_reference_main
#include "far.cpp"
#undef main
namespace {
struct Sample { std::array<double,9> xyz; std::vector<double> other; };
std::vector<Sample> trajectory(int displacement){
    offset=displacement;
    World scene;
    auto& space=*scene.coordinates;
    std::vector<Sample> result;
    for(int frame=0;frame<24;++frame){
        if(frame==9){
            d6space::Anchors anchors{};
            anchors[0]=d6space::Point{tx()+.125+3./65536,ty()-.375,tz()+.625};
            const auto local=space.joint(scene.d,anchors);
            CHECK(local.desc.frame[0].p.x==.125+3./65536);
            OK(host.update(scene.w,scene.j,&local,sizeof local));
        }
        const double sign=(frame/6)%2?-1.:1.;
        scene.a.applyCentralForce(btVector3(.375,2.5,-1.75)*sign);
        scene.a.applyTorque(btVector3(.125,-.25,.375)*sign);
        if(bullet())scene.b.applyCentralForce(btVector3(-.5,.75,-.875)*sign);
        if(physx())scene.c.applyCentralForce(btVector3(.25,-.5,.625)*sign);
        Driver call{scene.w};
        call.opt.flags=D6T_NATIVE|(route==3?D6T_INTERLEAVED:0);
        CHECK(Driver::run(&call)==1);
        CHECK(scene.sim.getTgsStatus().isOk() && scene.sim.getInterleavedIterationCount()==(cross()?6:0));
        D6XJointInfoV2 info{};OK(host.info(scene.w,scene.j,&info,sizeof info));
        CHECK(info.feedback_valid && !info.broken);
        Sample s;
        for(int j=0;j<3;++j){
            const auto& b=*scene.body[j];
            const auto p=space.position(b);
            s.xyz[3*j]=p.x-tx();s.xyz[3*j+1]=p.y-ty();s.xyz[3*j+2]=p.z-tz();
            const auto q=b.getOrientation();
            for(int k=0;k<3;++k){
                s.other.push_back(b.getLinearVelocity()[k]);
                s.other.push_back(b.getAngularVelocity()[k]);
                s.other.push_back(q[k]);
                s.other.push_back(b.getCenterOfMassPosition()[k]);
                if(!j){
                    s.other.push_back(info.force[1][k]*dt);
                    s.other.push_back(info.torque[1][k]*dt);
                    if(bullet())s.other.push_back(scene.fb.m_appliedForceBodyB[k]*dt);
                    if(physx())s.other.push_back(scene.fixed.getPhysXTgsFeedback().m_forceB[k]*dt);
                }
            }
            s.other.push_back(q.w());
        }
        for(auto value:s.other)CHECK(std::isfinite(value));
        if(frame==2){
            CHECK(std::abs(scene.a.getLinearVelocity().y())>1e-5 && std::abs(scene.a.getLinearVelocity().z())>1e-5);
            CHECK(scene.a.getAngularVelocity().length2()>1e-10);
        }
        result.push_back(s);
    }
    scene.close();return result;
}
}
int main(int argc,char** argv)try{
    CHECK(argc==2);
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    GET(X,host);GET(J,rows);GET(C,cache);GET(W,warm);GET(V,motion);GET(Z,spatial);
    std::puts("route,policy,tgs_float,reverse,offset,frames,dx");
    int tested=0;
    for(route=1;route<=4;++route)for(policy=1;policy<=3;++policy)
    for(mathMode=0;mathMode<=int(physx());++mathMode)for(reverseMode=0;reverseMode<2;++reverseMode){
        const auto base=trajectory(0);
        for(int distance:{2048,-2048}){
            const auto shifted=trajectory(distance);
            double dx=0;
            for(int t=0;t<24;++t){
                CHECK(base[t].other==shifted[t].other);
                for(int i=0;i<9;++i)peak(dx,base[t].xyz[i]-shifted[t].xyz[i]);
            }
            CHECK(dx<=1.e-5);
            std::printf("%d,%d,%d,%d,%d,24,%.17g\n",route,policy,mathMode,reverseMode,distance*512,dx);
            ++tested;
        }
    }
    CHECK(tested==84);OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    return 0;
}catch(const std::exception& e){std::fprintf(stderr,"motion route=%d float=%d %s\n",route,mathMode,e.what());return 1;}
