D6Status couple(H w,btPhysXCouplingConstraint& link,H a,H b) noexcept {
    return visit(w,[&](Context& c)->D6Status {
        bool found=false;
        for(int i=0;i<c.world.getNumConstraints();++i)if(c.world.getConstraint(i)==&link)found=true;
        if(!found || (a && c.world.getConstraintBackend(&link)!=BT_CONSTRAINT_BACKEND_PHYSX_TGS))
            return D6_INVALID;
        if((!a)!=(!b) || (a && a==b))return D6_INVALID;
        btPhysXD6Constraint* ref[2]{};uint64_t id[2]{};
        for(int i=0;a && i<2;++i){
            auto it=c.joints.find(i?b:a);
            if(it==c.joints.end() || !(ref[i]=it->second.joint.coordinate()))return D6X_STALE;
            id[i]=d6::LifecycleAccess::state(it->second.joint).diag.id;
            auto& end=i?link.getRigidBodyB():link.getRigidBodyA();
            if((&ref[i]->getRigidBodyA()!=&end)==(&ref[i]->getRigidBodyB()!=&end))return D6_INVALID;
        }
        if(a && (!id[0] || !id[1] || id[0]==id[1]))return D6_INVALID;
        if(link.getReference(0)==ref[0] && link.getReference(1)==ref[1]){
            if(!a)return D6_OK;
            btConstraintDescription desc;
            uint64_t label=1;
            while(label==id[0] || label==id[1])++label;
            if(link.writeDescription(label,btConstraintObjectRef(1,BT_CONSTRAINT_RIGID_BODY),
                    btConstraintObjectRef(2,BT_CONSTRAINT_RIGID_BODY),desc).isOk() && desc.m_constraintReferences.size()==2 &&
               desc.m_constraintReferences[0]==id[0] && desc.m_constraintReferences[1]==id[1])return D6_OK;
        }
        bool ok=false;
        if(auto* gear=dynamic_cast<btPhysXGearConstraint*>(&link))
            ok=gear->setHinges(ref[0],ref[1],id[0],id[1]).isOk();
        else if(auto* rack=dynamic_cast<btPhysXRackAndPinionConstraint*>(&link))
            ok=rack->setJoints(ref[0],ref[1],id[0],id[1]).isOk();
        if(!ok)return D6_INVALID;
        // Never reuse a projection across a change of coordinate source.
        for(auto& kv:c.joints)d6::LifecycleAccess::state(kv.second.joint).dropCache(D6_REUSE_TOPOLOGY_CHANGED);
        return D6_OK;
    });
}

extern "C" D6Status d6l_query(uint32_t version,uint32_t bytes,D6LHostV2* out){
    if(!out)return D6_INVALID;
    if(version!=D6L_ABI_V2)return D6_ABI_MISMATCH;
    if(bytes!=sizeof(*out))return D6_BUFFER_SIZE;
    if(btTwo::lifecycleVersion()!=version)return D6_UNSUPPORTED;
    *out=D6LHostV2{version,bytes,
        [](H w,H j,uint32_t n){
            return accessJoint(w,j,[&](Context&,Owned& e){return e.joint.setHistoryCapacity(n);});
        },
        [](H w,H j,D6LSampleV2* dst,uint32_t stride,uint32_t cap,uint32_t* count)->D6Status {
            if(!count || (!dst && cap))return D6_INVALID;
            if(stride!=sizeof(*dst))return D6_BUFFER_SIZE;
            return accessJoint(w,j,[&](Context&,Owned& e)->D6Status {
                auto& s=d6::LifecycleAccess::state(e.joint);
                *count=uint32_t(s.samples.size());
                if(!dst)return D6_OK;
                if(cap<*count)return D6_CAPACITY;
                for(uint32_t i=0;i<*count;++i){
                    const auto& r=s.samples[(s.head+i)%s.samples.size()];
                    D6LSampleV2 item{};
                    item.sequence=r.sequence;item.revision=r.revision;
                    item.backend=backend(r.backend);item.broken=r.broken;item.dt=r.dt;
                    for(int k=0;k<3;++k){
                        item.force[0][k]=r.forceA[k];item.force[1][k]=r.forceB[k];
                        item.torque[0][k]=r.torqueA[k];item.torque[1][k]=r.torqueB[k];
                        item.linear_impulse[0][k]=r.linearImpulseA[k];item.linear_impulse[1][k]=r.linearImpulseB[k];
                        item.angular_impulse[0][k]=r.angularImpulseA[k];item.angular_impulse[1][k]=r.angularImpulseB[k];
                        item.host_linear_impulse[k]=r.hostLinearImpulse[k];
                        item.host_angular_impulse[k]=r.hostAngularImpulse[k];
                    }
                    dst[i]=item;
                }
                return D6_OK;
            });
        },
        [](H w,uint32_t enable)->D6Status {
            if(enable>1)return D6_INVALID;
            return visit(w,[&](Context& c)->D6Status {
                c.life.active=enable;return D6_OK;
            });
        },
        [](H w,D6LStatsV2* p,uint32_t n){
            return publish(p,n,[&](D6LStatsV2& v){
                return visit(w,[&](Context& c)->D6Status {v=c.life;return D6_OK;});
            });
        },
        [](H w,const char* p){return storeState(w,p,false);},
        [](H w,const char* p){return storeState(w,p,true);}
    };
    return D6_OK;
}
