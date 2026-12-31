// The native P2P connects the contacting sphere to a collision-filtered
// follower. Both its feedback and the follower's momentum must account
// for the same impulse. No contact is synthesized by this test.
#include <d6g/host.h>
#include <tgs_settings.hpp>
#include "world_fixture.hpp"
#include <algorithm>

namespace {
D6CHostV2 history{};
const btVector3 X(1,0,0),Y(0,1,0),one(1,1,1);
const btScalar dt=btScalar(step.dt),mu=.5f,radius=.25f;
enum Surface { Hard, Force, Accel, Platform, Belt, Flight };
const char* names[]={"hard","force","acceleration","platform","belt","ccd"};
int kind=0,mixed=0,native=0,direction=0,frame=0;
unsigned contacts=0,patchRows=0,twists=0,worlds=0,flights=0,hits=0,transfer=0;
double worst=0;
void checkValue(double x,double y,int line,double tol=6e-5){
    if(!(std::abs(x-y)<=tol)){
        std::fprintf(stderr,"line %d measured %.12g expected %.12g ",line,x,y);
        throw std::runtime_error("impulse balance");
    }
    if(tol<=6e-5)worst=std::max(worst,std::abs(x-y));
}
#define NEAR(x,y) checkValue((x),(y),__LINE__)
void place(btRigidBody& body,const btVector3& p){
    const btTransform pose(btQuaternion::getIdentity(),p);
    body.setCenterOfMassTransform(pose);
    body.setInterpolationWorldTransform(pose);
}
struct Rig : Case {
    btRigidBody follower{1,nullptr,&shape,one};
    btPoint2PointConstraint link{body,follower,zero,zero};
    btJointFeedback feedback{};
    Rig(const btVector3& p,int positions,int velocities){
        sim.setTgsNativeFloatArithmetic(native!=0);
        sim.setTgsIterations(positions,velocities);
        sim.getSolverInfo().m_numIterations=positions+velocities;
        place(body,p);
        if(mixed){
            place(follower,p);follower.setFlags(0);
            follower.setActivationState(DISABLE_DEACTIVATION);
            sim.addRigidBody(&follower,1,0);
            link.setJointFeedback(&feedback);
        }
        d.backend=D6X_TGS;
        d.desc.axis[0].motion=D6_FREE;
        d.desc.limits_are_forces=1;
    }
    void start(){
        create();
        if(mixed)OK(d6::addBulletPGS(sim,link,true));
        D6COptionsV2 opt{D6C_ABI_V2,sizeof opt,D6C_SNAPSHOT|D6C_CACHE,0};
        OK(history.configure(w,j,&opt,sizeof opt));++worlds;
    }
    D6XJointInfoV2 tick(int rows){
        OK(h.step(w,&step,sizeof step));
        const auto& routes=sim.getContactRouting();
        CHECK(sim.getTgsStatus().isOk() && routes.getStatus().isOk());
        CHECK(!routes.getSceneFallbackPairCount() && !sim.getBulletPreparedContactRowCount());
        CHECK(sim.getTgsPreparedRowCount()==rows && sim.getBulletPreparedJointRowCount()==3*mixed);
        CHECK(sim.getInterleavedIterationCount()==mixed*sim.getSolverInfo().m_numIterations);
        D6CReportV2 report{};OK(history.report(w,j,&report,sizeof report));
        CHECK(report.route==unsigned(mixed?D6X_ROUTE_3B:D6X_ROUTE_2));
        CHECK(!report.nonzero_seed_rows && report.active_count==unsigned(rows));
        D6XJointInfoV2 info{};OK(h.info(w,j,&info,sizeof info));
        CHECK(info.prepare_calls==unsigned(frame) && info.feedback_valid && !info.broken && info.backend==D6X_TGS);
        return info;
    }
    btVector3 reaction()const{return mixed?feedback.m_appliedForceBodyB*dt:zero;}
    void stop(btRigidBody& other){
        auto& routes=sim.getContactRouting();
        routes.clearPairBackend(body,other);
        CHECK(routes.setSceneContactGeneration(false).isOk());
        sim.removeRigidBody(&other);
        if(mixed){sim.removeConstraint(&link);sim.removeRigidBody(&follower);}
        close();
    }
};

btScalar surface(){
    const bool slide=kind<=Accel,platform=kind==Platform;
    const auto spring=kind==Force?BT_CONSTRAINT_FORCE_SPRING:
                      kind==Accel?BT_CONSTRAINT_ACCELERATION_SPRING:BT_CONSTRAINT_NO_SPRING;
    btBoxShape box(btVector3(8,.5f,8));
    btRigidBody floor(0,nullptr,&box,zero);place(floor,-Y*.5f);
    if(platform){
        floor.setCollisionFlags(btCollisionObject::CF_KINEMATIC_OBJECT);
        floor.setActivationState(DISABLE_DEACTIVATION);
    }
    Rig f(Y*.5f,slide?1:8,slide?1:2);
    auto& ball=f.body;ball.setMassProps(2,Y);ball.updateInertiaTensor();
    auto& w=f.sim;w.addRigidBody(&floor);
    migrated::patch(w,ball,floor,mu);
    auto& routes=w.getContactRouting();
    btPhysXContactSceneShapeSettings shape;
    shape.m_endpoint.m_minTorsionalPatchRadius=slide?radius:0;
    auto& material=shape.m_material.m_values;
    material.m_staticFriction=material.m_dynamicFriction=mu;
    if(kind==Force || kind==Accel){
        material.m_restitution=-2048;material.m_damping=32;
        if(kind==Accel)material.m_flags=BT_PHYSX_CONTACT_ACCELERATION_SPRING;
    }
    CHECK(routes.setSceneShapeSettings(floor,shape).isOk());
    auto& d=f.d.desc;
    d.frame[0].p.y=.5f;
    d.axis[0].drive={0,128,slide?24.f:4.f,0,1};
    d.axis[1].drive={0,128,16,0,1};d.axis[1].target_velocity=-16;
    if(slide){
        d.axis[0].target_velocity=direction*16;
        d.angular_config=D6_SWING_TWIST;d.swing1={0,128,8,0,1};
        d.angular_velocity.y=-direction*16;
    }
    f.start();
    btScalar normal=0,floorX=0;
    for(frame=1;frame<=(slide?1:8);++frame){
        // Reverse at mid-run without rebuilding the motor or either body.
        const int sign=frame<=4?direction:-direction;
        const btScalar speed=sign*2;
        if(platform){
            floorX+=speed*dt;
            CHECK(floor.setPhysXKinematicTarget(btTransform(btQuaternion::getIdentity(),X*floorX-Y*.5f)));
        }
        if(kind==Belt && (frame==1 || frame==5)){
            btPhysXContactPairSettings pair;
            pair.m_enablePatchFriction=true;pair.m_hasTargetVelocity=true;
            pair.m_targetVelocity=2*X;
            CHECK(routes.setPairBackend(sign>0?ball:floor,sign>0?floor:ball,
                BT_CONSTRAINT_BACKEND_PHYSX_TGS,pair).isOk());
        }
        const auto v0=ball.getLinearVelocity(),v1=f.follower.getLinearVelocity();
        const auto spin0=ball.getAngularVelocity().y();
        const auto info=f.tick(slide?3:2);
        CHECK(routes.getPairBackend(ball,floor)==BT_CONSTRAINT_BACKEND_PHYSX_TGS);
        const auto stats=routes.getSceneNarrowPhaseStatistics();
        CHECK(stats.m_pcmPairs==1 && !stats.m_legacyPairs);
        CHECK(routes.getPreparedManifoldCount()==1 && routes.getPreparedNormalRowCount()==1);
        CHECK(routes.getPreparedFrictionRowCount()==2+int(slide) &&
              routes.getPreparedTorsionalRowCount()==int(slide));
        CHECK(f.dispatcher.getNumManifolds()==1);
        const auto& m=*f.dispatcher.getManifoldByIndexInternal(0);
        const int slot=m.getBody0()==&ball?0:1;
        const btScalar orientation=slot?-1:1;
        const auto* scene=routes.getSceneContactFrame(m);
        CHECK(m.getNumContacts()==1 && scene && scene->m_input.m_points.size()==1);
        const auto& input=scene->m_input;
        const auto& p=input.m_points[0];
        CHECK(input.m_endpoints[1-slot].m_type==(platform?BT_PHYSX_CONTACT_KINEMATIC:BT_PHYSX_CONTACT_STATIC));
        CHECK(p.m_material.getSpringMode()==spring && input.m_hasTargetVelocity==(kind==Belt));
        NEAR(p.m_targetVelocity.x()*orientation,kind==Belt?speed:0);
        NEAR(floor.getCenterOfMassPosition().x(),floorX);
        NEAR(floor.getLinearVelocity().x(),platform?speed:0);
        const auto* n=routes.getNormalImpulses(m);
        const auto* t=routes.getFrictionImpulses(m);
        CHECK(n && n->size()==1 && t && t->size()==1 && (*n)[0].m_patchIndex==(*t)[0].m_patchIndex);
        normal=(*n)[0].m_impulse;
        const auto tangent=(*t)[0].getWorldImpulse().x()*orientation;
        const auto& marker=m.getContactPoint(0);
        CHECK(normal>0 && !marker.m_appliedImpulseLateral1 && !marker.m_appliedImpulseLateral2);
        NEAR(marker.m_appliedImpulse,normal);
        btScalar twist=0;
        if(slide){
            const auto* a=routes.getTorsionalImpulses(m);
            CHECK(a && a->size()==1 && (*a)[0].m_patchIndex==(*n)[0].m_patchIndex);
            NEAR((*a)[0].m_effectiveRadius,radius);
            twist=(*a)[0].getWorldAngularImpulse().y()*orientation;++twists;
            NEAR(twist,-sign*mu*radius*normal);
            NEAR(info.torque[1][1]*dt,sign*8*dt);
            NEAR(info.force[1][0]*dt,sign*24*dt);
        }
        const auto j=f.reaction();
        const auto v=ball.getLinearVelocity();
        NEAR(info.force[1][1]*dt,-16*dt);
        NEAR(tangent,(slide?-sign:sign)*mu*normal);
        NEAR(2*(v.x()-v0.x()),info.force[1][0]*dt+tangent-j.x());
        NEAR(2*(v.y()-v0.y()),normal-16*dt-j.y());
        NEAR(ball.getAngularVelocity().y()-spin0,twist+info.torque[1][1]*dt);
        if(mixed){
            NEAR((f.follower.getLinearVelocity()-v1-j).length(),0);
            if(j.length()>1e-6)++transfer;
        }
        if(slide){
            // The first SI visit starts at rest. Only the second can change
            // the closing velocity. The two normal updates are otherwise
            // identical, with the acceleration spring cancelling body mass.
            const auto c=dt*(32+2048*dt);
            const auto g=kind==Hard?btScalar(1):c/(c+(kind==Force?2:1));
            NEAR(normal,g*((2-g)*16*dt+j.y()));
        }else NEAR(normal,16*dt);
        std::fprintf(out,"%s,%d,%d,%d,%d,%d,1,2,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,0,0\n",
            names[kind],mixed,native,sign,frame,3*mixed,int(slide),double(normal),double(tangent),
            double(twist),double(j.x()),double(v.x()),double(v.y()));
        ++contacts;patchRows+=2;
    }
    f.stop(floor);
    return normal;
}

double sweep(bool enabled){
    btBoxShape box(btVector3(.05f,4,4));
    btRigidBody wall(0,nullptr,&box,zero);
    Rig f(-X,8,2);
    auto& w=f.sim;auto& routes=w.getContactRouting();
    btPhysXContactSceneParameters scene;
    scene.m_enableCcd=enabled;scene.m_ccdPairFlags=BT_PHYSX_SCENE_DETECT_CCD;
    CHECK(routes.setSceneContactGeneration(true,scene).isOk());
    CHECK(routes.setDefaultBackend(BT_CONSTRAINT_BACKEND_PHYSX_TGS,true).isOk());
    w.addRigidBody(&wall);
    btPhysXContactSceneShapeSettings settings;
    auto& m=settings.m_material.m_values;
    m.m_staticFriction=m.m_dynamicFriction=m.m_restitution=0;
    CHECK(routes.setSceneShapeSettings(f.body,settings).isOk() && routes.setSceneShapeSettings(wall,settings).isOk());
    btPhysXCcdBodySettings ccd;ccd.m_enableCcd=true;
    CHECK(routes.setSceneCcdBodySettings(f.body,ccd).isOk());
    f.d.desc.axis[0].drive={0,128,32768,0,1};f.d.desc.axis[0].target_velocity=2048;
    f.start();frame=1;
    auto info=f.tick(1);
    CHECK(!routes.getPreparedNormalRowCount() && !routes.getPreparedFrictionRowCount());
    const auto& impacts=routes.getSceneCcdContacts();
    CHECK(impacts.size()==int(enabled));
    const double j=f.reaction().x(),v=f.body.getLinearVelocity().x(),x=f.body.getCenterOfMassPosition().x();
    double toi=0,impulse=0;
    NEAR(info.force[1][0]*dt,256);
    if(mixed){NEAR(f.follower.getLinearVelocity().x(),j);CHECK(j>0);}
    if(enabled){
        const auto& hit=impacts[0];CHECK(hit.m_responded && hit.m_clipped && hit.m_pairId);
        const int i=hit.m_shapes[0].m_object==&f.body?0:1;
        CHECK(hit.m_shapes[i].m_object==&f.body && hit.m_shapes[1-i].m_object==&wall);
        impulse=hit.m_normalImpulse;toi=hit.m_fraction;
        CHECK(impulse>0 && toi>0 && toi<1 && routes.getSceneNarrowPhaseStatistics().m_ccdSweeps>0);
        checkValue(x,-.55,__LINE__,.002);checkValue(v,0,__LINE__,.002);
        checkValue(hit.m_preLinear[i].x(),256-j,__LINE__,.002);++hits;
    }else CHECK(x>-.55);
    checkValue(v,256-j-impulse,__LINE__,.002);
    std::fprintf(out,"ccd,%d,%d,0,1,%d,0,0,0,0,0,0,%.12g,%.12g,0,%.12g,%.12g\n",
        mixed,native,3*mixed,j,v,toi,impulse);
    ++flights;f.stop(wall);
    return enabled?toi:x+1;
}
}

int main(int argc,char** argv)try{
    CHECK(argc==3);out=std::fopen(argv[2],"w");CHECK(out);
    std::fprintf(out,"surface,mixed,native_float,sign,step,si_rows,normal_rows,patch_rows,twist_rows,normal,tangent,twist,p2p_x,vx,vy,toi,ccd_impulse\n");
    H module=0;OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],std::strlen(argv[1]),&module));OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof h,&h));
    OK(api.extension(session,D6K_EXT_HOST,D6K_ABI_V2,sizeof k,&k));
    OK(api.extension(session,D6R_EXT_HOST,D6R_ABI_V2,sizeof r,&r));
    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof history,&history));
    for(mixed=0;mixed<2;++mixed)for(native=0;native<2;++native){
        for(int dir:{-1,1}){
            direction=dir;
            kind=Hard;const auto rigid=surface();
            kind=Force;const auto force=surface();
            kind=Accel;const auto accel=surface();
            CHECK(force<accel && accel<rigid);
            kind=Platform;surface();kind=Belt;surface();
        }
        kind=Flight;const auto travel=sweep(false);const auto toi=sweep(true);
        checkValue(toi,.45/travel,__LINE__,.002);
    }
    CHECK(worlds==48 && contacts==152 && patchRows==304 && twists==24 && flights==8 && hits==4 && transfer>=12);
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    CHECK(!std::ferror(out) && !std::fclose(out));
    std::printf("ROUTING PASS worlds=%u contacts=%u patch=%u twist=%u flights=%u hits=%u transfer=%u worst=%.8g\n",
        worlds,contacts,patchRows,twists,flights,hits,transfer,worst);
    return 0;
}catch(const std::exception& e){
    std::fprintf(stderr,"routing surface=%s mixed=%d native=%d dir=%d frame=%d %s\n",
        names[kind],mixed,native,direction,frame,e.what());return 1;
}
