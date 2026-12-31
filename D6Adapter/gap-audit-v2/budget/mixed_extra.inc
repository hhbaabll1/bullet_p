    // Use one distinct loaded companion per dynamic endpoint in both topologies.
    const bool usePoint=route!=2, useFixed=route!=1, isTgs=route==2 || route==4;
    struct Neighbour {
        btRigidBody b;
        btJointFeedback feedback{};
        std::unique_ptr<btPoint2PointConstraint> point;
        std::unique_ptr<btPhysXFixedConstraint> fixed;
        double peak=0;
        Neighbour(btBoxShape& shape,btRigidBody& parent,bool native):
          b(1,nullptr,&shape,btVector3(1,2,4)){
            b.setFlags(0);b.setActivationState(DISABLE_DEACTIVATION);
            b.setCenterOfMassTransform(parent.getCenterOfMassTransform());
            b.setInterpolationWorldTransform(parent.getCenterOfMassTransform());
            const auto& id=btTransform::getIdentity();
            const btVector3 zero(0,0,0);
            if(native){
                point.reset(new btPoint2PointConstraint(parent,b,zero,zero));
                point->enableFeedback(true);point->setJointFeedback(&feedback);
            }else fixed.reset(new btPhysXFixedConstraint(parent,b,id,id));
        }
        btTypedConstraint* key(){return point?static_cast<btTypedConstraint*>(point.get()):fixed.get();}
    };
    std::vector<std::unique_ptr<Neighbour>> peers;
    std::vector<double> peakD6;
    int nSI=0,nTgs=0,nOverlap=0,ready=0,captured=0,position=0,velocity=0,nonzero=0;
    uint64_t digest=1469598103934665603ULL;
    void addNeighbours(){
        REQUIRE_FP(!a.ipc);
        host->setTgsIterations(4,1);host->setTgsNativeFloatArithmetic(false);
        REQUIRE_FP(host->getTgsStatus().isOk());
        if(!isTgs)opt.flags|=D6T_NATIVE;
        if(route==3)opt.flags|=D6T_INTERLEAVED;
        peakD6.resize(z.n);
        for(int n=1;n<=z.n;++n)for(bool native:{true,false}) {
            if(!(native?usePoint:useFixed))continue;
            peers.emplace_back(new Neighbour(shape,*bodies[n],native));
            auto& peer=*peers.back();
            host->addRigidBody(&peer.b,0,0);
            host->addConstraint(peer.key(),true);
            const auto backend=native?BT_CONSTRAINT_BACKEND_BULLET:BT_CONSTRAINT_BACKEND_PHYSX_TGS;
            REQUIRE_FP(host->setConstraintBackend(peer.key(),backend).isOk());
            REQUIRE_FP(host->getConstraintBackend(peer.key())==backend);
        }
        REQUIRE_FP(host->getNumConstraints()==int(peers.size())+z.n);
        for(int n=0;n<z.n;++n){
            auto* q=host->getConstraint(n);
            REQUIRE_FP(host->getConstraintBackend(q)==(isTgs?BT_CONSTRAINT_BACKEND_PHYSX_TGS:BT_CONSTRAINT_BACKEND_BULLET));
        }
    }
    void removeNeighbours(){
        for(auto it=peers.rbegin();it!=peers.rend();++it){
            host->removeConstraint((*it)->key());host->removeRigidBody(&(*it)->b);
        }
        peers.clear();
    }
    void loadPeers(){
        for(auto& q:peers)q->b.applyCentralForce(q->point?btVector3(-.05,.002,0):btVector3(.03,0,.005));
    }
    void body(Record& rec,btRigidBody& q){
        rec.state(q.getCenterOfMassPosition(),q.getLinearVelocity(),q.getAngularVelocity(),q.getOrientation());
    }
    void inspect(int frame){
        REQUIRE_FP(host->lastStatus()==D6_OK && host->getTgsStatus().isOk());
        REQUIRE_FP(!dispatch.getNumManifolds() && !host->getBulletPreparedContactRowCount());
        nSI=host->getBulletPreparedJointRowCount();nTgs=host->getTgsPreparedRowCount();
        nOverlap=host->getInterleavedIterationCount();
        REQUIRE_FP(nTgs==z.n*(6*int(isTgs)+6*int(useFixed)));
        if(useFixed)REQUIRE_FP(nSI==z.n*(3*int(usePoint)+6*int(!isTgs)));
        REQUIRE_FP(nOverlap==(route>2?5:0));
        Record rec;
        for(auto& b:bodies)body(rec,*b);
        for(auto& q:peers){
            body(rec,q->b);
            const auto f=q->point?q->feedback.m_appliedForceBodyB:q->fixed->getPhysXTgsFeedback().m_forceB;
            REQUIRE_FP(std::isfinite(double(f.length())));
            q->peak=std::max(q->peak,double(f.length()));
            for(int k=0;k<3;++k)rec.put(double(f[k]));
        }
        for(int n=0;n<z.n;++n){
            H id=joints[n];
            D6XJointInfoV2 x{};SUCCESS(a.h.info(w,id,&x,sizeof x));
            REQUIRE_FP(x.feedback_valid && x.batch_valid && !x.broken && x.prepare_calls==unsigned(frame+1));
            REQUIRE_FP(x.backend==unsigned(isTgs?D6X_TGS:D6X_PGS));
            for(int k=0;k<3;++k){
                rec.put(x.force[1][k]);rec.put(x.torque[1][k]);
                peakD6[n]=std::max(peakD6[n],std::abs(x.force[1][k]));
            }
            D6TTraceV2 tr{};
            if(!isTgs){
                SUCCESS(a.phases.read(w,id,&tr,sizeof tr));
                REQUIRE_FP(tr.count==6 && tr.position_iterations==4 && tr.velocity_iterations==1);
                REQUIRE_FP(tr.completed==unsigned(frame+1));
                for(unsigned k=0;k<tr.count;++k){
                    auto& row=tr.rows[k];
                    rec.impulse(row.position_total,row.velocity_total,row.lower,row.upper);
                }
            }
            if(!z.mode)continue;
            D6CReportV2 c{};
            SUCCESS(a.cache.report(w,id,&c,sizeof c));
            REQUIRE_FP(c.route==unsigned(route) && c.backend==x.backend && c.active_count==6);
            if(!isTgs)REQUIRE_FP(tr.position_seed_rows==c.position_seed_rows && tr.velocity_seed_rows==c.velocity_seed_rows);
            if(!frame || z.mode==1)REQUIRE_FP(!c.position_seed_rows && !c.velocity_seed_rows && !c.nonzero_seed_rows);
            if(isTgs || z.mode!=3)REQUIRE_FP(!c.velocity_seed_rows);
            captured+=c.capture==D6_REUSE_READY;ready+=c.admission==D6_REUSE_READY;
            position+=__builtin_popcount(c.position_seed_rows);
            velocity+=__builtin_popcount(c.velocity_seed_rows);
            nonzero+=__builtin_popcount(c.nonzero_seed_rows);
        }
        for(double v:rec.data){
            uint64_t b;std::memcpy(&b,&v,8);
            digest^=b;digest*=1099511628211ULL;
        }
    }
    void runGrid(){
        addNeighbours();
        const bool reject=isTgs && z.mode==3;
        int rejection=0;
        if(reject){
            // Velocity Restart belongs to the two-phase SI API. Never substitute a warm TGS step.
            Record before,after;
            for(auto& b:bodies)body(before,*b);
            for(auto& p:peers)body(before,p->b);
            auto request=opt;
            request.flags|=D6T_NATIVE;
            if(route==4)request.flags|=D6T_INTERLEAVED;
            rejection=a.phases.step(w,&request,sizeof request,&tick,sizeof tick);
            REQUIRE_FP(rejection==D6_UNSUPPORTED);
            for(auto& b:bodies)body(after,*b);
            for(auto& p:peers)body(after,p->b);
            REQUIRE_FP(before.data==after.data);
            for(H id:joints){
                D6XJointInfoV2 d{};SUCCESS(a.h.info(w,id,&d,sizeof d));
                REQUIRE_FP(!d.prepare_calls && !d.completed && d.backend==D6X_TGS);
            }
        }else for(int f=0;f<40;++f){loadPeers();step();inspect(f);}
        int d6=0,native=0,migrated=0;
        for(double f:peakD6)d6+=f>1e-9;
        for(auto& p:peers)if(p->peak>1e-9){if(p->point)++native;else ++migrated;}
        if(!reject){
            REQUIRE_FP(d6==z.n && native==int(usePoint)*z.n && migrated==int(useFixed)*z.n);
            if(z.mode>=2)REQUIRE_FP(position && nonzero && (z.mode!=3 || velocity));
        }
        std::printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%016llx\n",
            reject?0:40,rejection,nSI,nTgs,nOverlap,d6,native,migrated,captured,ready,position,velocity,nonzero,(unsigned long long)digest);
        removeNeighbours();
    }
