// Built in the existing private host binding. All outputs use publish().
#include "members.inc"
static uint32_t domainBytes(uint32_t domain) {
    return domain<=D6N_PHASE_BREAK?sizeof(float):sizeof(btScalar);
}
D6Status numericContract(const D6NRequestV2* in,uint32_t n,D6NContractV2* out,uint32_t bytes) {
    if(auto rc=check(in,n))return rc;
    if(in->route<D6X_ROUTE_1 || in->route>D6X_ROUTE_3B || in->profile>D6N_REQUIRE_FP64)return D6_INVALID;
    if(in->profile==D6N_REQUIRE_FP64 || (in->profile==D6N_REQUIRE_FP32 && sizeof(btScalar)!=4))
        return D6_UNSUPPORTED;
    return publish(out,bytes,[&](D6NContractV2& v)->D6Status{
        v.version=D6N_ABI_V2; v.size=sizeof(v); v.route=in->route;
        v.backend=(in->route==D6X_ROUTE_1 || in->route==D6X_ROUTE_3A)?D6X_PGS:D6X_TGS;
        v.scalar_bytes=v.integration_bytes=v.checkpoint_body_bytes=sizeof(btScalar);
        v.checkpoint_source_bytes=v.source_dt_bytes=sizeof(float);
        v.feedback_carrier_bytes=sizeof(double);
        v.round_nearest=v.gradual_underflow=1;
        for(unsigned i=0;i<D6N_DOMAIN_COUNT;++i)v.domain_bytes[i]=domainBytes(i);
        return D6_OK;
    });
}
D6Status numericProject(uint32_t domain,double x,uint32_t flags,D6NValueV2* out,uint32_t n) {
    if(domain>=D6N_DOMAIN_COUNT || (flags&~D6N_EXACT))return D6_INVALID;
    return publish(out,n,[&](D6NValueV2& v)->D6Status {
        if(!d6n::environment())return D6_UNSUPPORTED;
        v.version=D6N_ABI_V2;v.size=sizeof(v);v.domain=domain;v.bytes=domainBytes(domain);
        if(domain==D6N_DT){
            btScalar h=0;float f=0;
            if(!d6n::step(x,h,f,flags))return D6X_RANGE;
            v.represented=h;v.source_dt=f;v.source_dt_rounded=(x!=f);
        }else if(domain==D6N_PHASE_BREAK){
            btScalar host;
            if(x<0 || !d6n::input(x,host))return D6X_RANGE;
            v.represented=d6n::breakLimit(host);
            if(flags && v.represented!=x)return D6X_RANGE;
        }else if(v.bytes==sizeof(float)){
            float f=0;
            if(!d6n::input(x,f,flags) || (domain==D6N_BREAK_THRESHOLD && x<0))return D6X_RANGE;
            v.represented=f;
        }else if(!d6n::input(x,v.represented) || (domain==D6N_BREAK_THRESHOLD && x<0))return D6X_RANGE;
        v.rounded=(x!=v.represented);
        return D6_OK;
    });
}
D6Status numericEncode(const D6NJointV2* a,uint32_t n,uint32_t flags,D6XJointV2* out,uint32_t size){
    if(auto rc=check(a,n))return rc;
    if(flags&~D6N_EXACT)return D6_INVALID;
    if(!d6n::environment())return D6_UNSUPPORTED;
    return publish(out,size,[&](D6XJointV2& b)->D6Status{
        return copyJoint(*a,b,flags)?D6Status(D6_OK):D6Status(D6X_RANGE);
    });
}
D6Status numericDecode(const D6XJointV2* a,uint32_t n,D6NJointV2* out,uint32_t size){
    if(auto rc=check(a,n))return rc;
    if(!d6n::environment())return D6_UNSUPPORTED;
    return publish(out,size,[&](D6NJointV2& b)->D6Status{
        return copyJoint(*a,b,true)?D6Status(D6_OK):D6Status(D6X_RANGE);
    });
}
D6Status numericWiden(const D6BatchV1* a,uint32_t n,D6NBatchV2* out,uint32_t size){
    if(!a)return D6_INVALID;
    if(n!=sizeof(*a) || a->size!=sizeof(*a))return D6_BUFFER_SIZE;
    if(a->version!=D6PREP_ABI_V1)return D6_ABI_MISMATCH;
    if(a->count>D6PREP_MAX_ROWS)return D6_CAPACITY;
    if(!d6n::environment())return D6_UNSUPPORTED;
    return publish(out,size,[&](D6NBatchV2& b)->D6Status{
        return copyBatch(*a,b,true)?D6Status(D6_OK):D6Status(D6X_RANGE);
    });
}
D6Status numericInspect(H w,H j,D6NStateV2* out,uint32_t n){
    if(!d6n::environment())return D6_UNSUPPORTED;
    return publish(out,n,[&](D6NStateV2& v)->D6Status{
        if(auto rc=info(w,j,&v.info,sizeof v.info))return rc;
        v.version=D6N_ABI_V2;v.size=sizeof(v);v.scalar_bytes=sizeof(btScalar);v.backend=v.info.backend;
        return accessJoint(w,j,[&](Context& c,Owned& e)->D6Status{
            for(unsigned k=0;k<2;++k){
                v.rotation[k][3]=1;
                if(!e.bodies[k])continue;
                const auto it=c.bodies.find(e.bodies[k]);
                if(it==c.bodies.end() || !it->second)return D6X_STALE;
                const auto& b=*it->second;
                const auto& tr=b.getCenterOfMassTransform();
                const auto q=tr.getRotation();
                v.inverse_mass[k]=b.getInvMass();
                if(!std::isfinite(v.inverse_mass[k]))return D6X_RANGE;
                for(int i=0;i<3;++i){
                    v.position[k][i]=tr.getOrigin()[i];v.inverse_inertia[k][i]=b.getInvInertiaDiagLocal()[i];
                    v.linear_velocity[k][i]=b.getLinearVelocity()[i];v.angular_velocity[k][i]=b.getAngularVelocity()[i];
                    if(!std::isfinite(v.position[k][i]) || !std::isfinite(v.inverse_inertia[k][i]) ||
                       !std::isfinite(v.linear_velocity[k][i]) || !std::isfinite(v.angular_velocity[k][i]))return D6X_RANGE;
                }
                for(int i=0;i<4;++i){
                    if(!std::isfinite(q[i]))return D6X_RANGE;
                    v.rotation[k][i]=q[i];
                }
            }
            return D6_OK;
        });
    });
}
