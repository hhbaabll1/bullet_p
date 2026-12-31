    // Stage feedback in impulse units. Only commit after integration and
    // the post-tick return, before the host publishes its break events.
    void phaseFeedback(btTwo::Session& call,bool commit){
        auto& t=*s.phase;
        if(commit){
            for(unsigned k=0;k<2;++k){
                auto it=call.motion.find(s.ends[k].body);
                if(it==call.motion.end() || !it->second.integrated)continue;
                const auto& m=it->second;
                t.integrated|=1u<<k;
                for(unsigned axis=0;axis<3;++axis){
                    t.position_linear[k][axis]=m.linear[axis];t.position_angular[k][axis]=m.angular[axis];
                    t.final_linear[k][axis]=m.finalLinear[axis];t.final_angular[k][axis]=m.finalAngular[axis];
                }
            }
            btPhysXTgsFeedback result;
            result.m_forceA=m_feedback.m_appliedForceBodyA;result.m_forceB=m_feedback.m_appliedForceBodyB;
            result.m_torqueA=m_feedback.m_appliedTorqueBodyA;result.m_torqueB=m_feedback.m_appliedTorqueBodyB;
            result.m_linearImpulse=m_linearImpulse;result.m_angularImpulse=m_angularImpulse;
            result.m_broken=t.broken;
            onPhysXTgsFeedback(result);
            if(t.broken)setEnabled(false);
            t.completed=s.diag.completed+1;
            return;
        }
        t.version=D6T_ABI_V2;t.size=sizeof t;t.flags=call.flags;t.stored=s.rowStored;
        t.position_iterations=call.positions;t.velocity_iterations=call.velocities;t.dt=s.duration;
        t.count=unsigned(prepared.size());
        float totals[D6PREP_MAX_ROWS]{};
        for(unsigned i=0;i<t.count;++i){
            const auto& p=prepared[i];
            auto it=call.history.find(&p);
            if(it==call.history.end() || p.positionCount!=call.positions || p.velocityCount!=call.velocities ||
               p.program.calls!=unsigned(call.positions+call.velocities) || !p.ready || p.program.failed || !std::isfinite(p.velocityImpulse))
                throw std::runtime_error("incomplete phase");
            const auto& pair=it->second;
            if(pair.positionApplied)t.position_seed_rows|=1u<<i;
            if(pair.velocityApplied)t.velocity_seed_rows|=1u<<i;
            t.rows[i]={pair.position,p.positionImpulse,pair.velocity,p.velocityImpulse,
                       p.lastPositionRhs,p.lastVelocityRhs,p.lower,p.upper};
            totals[i]=detail::narrow(p.velocityImpulse);
            const auto& r=m_prepared.m_rows[int(i)];
            if(!r.m_outputForce)continue;
            const auto impulse=p.velocityImpulse;
            const auto force=impulse/s.duration;
            m_feedback.m_appliedForceBodyA+=r.m_linearA*force;
            m_feedback.m_appliedForceBodyB+=r.m_linearB*force;
            m_feedback.m_appliedTorqueBodyA+=r.m_angularA*force;
            m_feedback.m_appliedTorqueBodyB+=r.m_angularB*force;
        }
        auto threshold=[](btScalar x) {
            return x>=btScalar(std::numeric_limits<float>::max()) ? std::numeric_limits<float>::max() : float(x);
        };
        D6Vec3 linear{},angular{};bool broken=false;
        if(!d6t::evaluate(s.advanced->plan.active,s.batch.body0_world_offset,totals,float(s.duration),
            threshold(m_common.m_breakForce),threshold(m_common.m_breakTorque),linear,angular,broken))
            throw std::runtime_error("invalid original D6 feedback");
        m_linearImpulse=vec(linear);m_angularImpulse=vec(angular);t.broken=broken;
        for(int i=0;i<3;++i){
            t.linear_impulse[i]=m_linearImpulse[i];t.angular_impulse[i]=m_angularImpulse[i];
            if(!std::isfinite(m_linearImpulse[i]/s.duration) || !std::isfinite(m_angularImpulse[i]/s.duration) ||
               !std::isfinite(m_feedback.m_appliedForceBodyA[i]) || !std::isfinite(m_feedback.m_appliedForceBodyB[i]) ||
               !std::isfinite(m_feedback.m_appliedTorqueBodyA[i]) || !std::isfinite(m_feedback.m_appliedTorqueBodyB[i]))
                throw std::runtime_error("invalid feedback");
        }
    }
