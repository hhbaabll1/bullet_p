// Scoped access to a rigid 1D row. Inspect and seed run the same lever-arm
// reconstruction and projection as the actual solver. Neither advances time,
// records a residual, nor performs an extra unconstrained velocity update.
enum TgsOperation { TgsInspect, TgsSeed, TgsCustom };
struct TgsVisit
{
    btHook::Batch& batch;
    int slot;
    TgsOperation op;

    void sample(const PreparedRow& r, const BodyState& a, const BodyState& b,
                const btVector3& angA, const btVector3& angB, bool native,
                btScalar unit, btScalar rhs, btScalar multiplier, bool skip) const
    {
        auto& v=batch.rows[slot].row;
        v.linear[0]=r.source.m_linearA;
        v.linear[1]=r.source.m_linearB;
        v.angular[0]=angA;
        v.angular[1]=angB;
        const BodyState* ends[2]={&a,&b};
        for (int k=0;k<2;++k)
        {
            const BodyState& s=*ends[k];
            if (native && isDynamic(s))
            {
                using btPhysXTgsNativeMath::vector;
                v.velocity[k]=vector(s.native.linear);
                v.spin[k]=vector((s.native.sqrtInverseInertia*s.native.angular).multiply(s.native.angularMask));
            }
            else
            {
                v.velocity[k]=s.body->getLinearVelocity();
                v.spin[k]=s.body->getAngularVelocity();
            }
        }
        v.impulse=r.impulse;
        // Native kernels clamp with FP32 bounds, even in a double build.
        v.lower=native ? btScalar(float(r.source.m_minImpulse)) : r.source.m_minImpulse;
        v.upper=native ? btScalar(float(r.source.m_maxImpulse)) : r.source.m_maxImpulse;
        v.diagonal=unit>0 ? btScalar(1)/unit : 0;
        v.rhs=skip ? 0 : rhs;
        v.velocityMultiplier=skip ? 0 : multiplier;
        v.cfm=0;
    }

    btScalar requested(btScalar unit) const
    {
        if (!(unit>0) || !btConstraintScalarFinite(unit))
            btHook::fail("no finite TGS response");
        // Both entry points check for finite, bounded and representable
        // totals, then round to the selected backend before returning.
        return op==TgsSeed ? batch.rows[slot].seed : batch.kernel(slot);
    }
};
// BATCH
// A global batch for the regular path, one local batch per CPU task. Local
// tasks can have different position/velocity boundaries in the same sweep.
struct TgsBatch
{
    btHook::Batch batch;
    btAlignedObjectArray<PreparedRow>& rows;
    btAlignedObjectArray<BodyState>& bodies;
    const int first, end;
    const bool native;
    const btAlignedObjectArray<btSolverBody>* published;
    bool position=true;
    btScalar elapsed=0;

    TgsBatch(btAlignedObjectArray<PreparedRow>& r, btAlignedObjectArray<BodyState>& b,
        int begin, int limit, btScalar dt, bool useNative,
        const btAlignedObjectArray<btSolverBody>* pool=nullptr) :
        rows(r), bodies(b), first(begin), end(limit), native(useNative), published(pool)
    {
        batch.reset(BT_HOOK_TGS,dt,native,true);
        for (int i=first;i<end;++i)
            batch.add(rows[i].owner,rows[i].index);
        batch.refresh=[this](){
            for (int i=first;i<end;++i)
            {
                visit(i,TgsInspect);
                if (!published) continue;
                // CPU batches take their boundary velocities from the solver
                // pool. Other joints, SI or contact tasks may have run since
                // the last visit to this row's private TGS body state.
                auto& record=batch.rows[i-first].row;
                const int ids[]={rows[i].bodyA,rows[i].bodyB};
                for (int k=0;k<2;++k)
                {
                    auto* body=bodies[ids[k]].body;
                    const int id=body->getCompanionId();
                    if (id<0 || id>=published->size()) continue;
                    const auto& solver=(*published)[id];
                    if (solver.m_originalBody!=body) continue;
                    record.velocity[k]=solver.m_linearVelocity+solver.m_externalForceImpulse+solver.m_deltaLinearVelocity;
                    record.spin[k]=solver.m_angularVelocity+solver.m_externalTorqueImpulse+solver.m_deltaAngularVelocity;
                }
            }
        };
        batch.prepared();
        published=nullptr;
    }
    void visit(int i,TgsOperation op)
    {
        TgsVisit view{batch,i-first,op};
        const TgsVisit* selected=op==TgsCustom && !batch.rows[i-first].custom ? nullptr : &view;
        if (native) solveNativeRow(rows[i],rows,bodies,float(elapsed),position,selected);
        else solveRow(rows[i],rows,bodies,elapsed,position,selected);
    }
    void before(int iteration,bool isPosition,btScalar time)
    {
        position=isPosition;
        elapsed=time;
        batch.before(iteration,position?BT_HOOK_POSITION:BT_HOOK_VELOCITY);
    }
    bool hasSeed(int i) const
    {
        const auto& q=batch.rows[i-first];
        return q.seeded && q.seed!=0;
    }
};

// A seed is a total accumulated impulse and its matching response. Only touch
// participating endpoints, so unrelated SI rows retain their exact deltas.
void seedTgsBatches(const std::vector<std::unique_ptr<TgsBatch>>& all,
                    btAlignedObjectArray<btSolverBody>& pool, bool native)
{
    std::unordered_map<btRigidBody*,BodyState*> affected;
    for (const auto& b:all) if (b)
        for (int i=b->first;i<b->end;++i) if (b->hasSeed(i))
        {
            auto& row=b->rows[i];
            for (int k:{row.bodyA,row.bodyB})
            {
                auto& x=b->bodies[k];
                if (isDynamic(x) && x.body->isActive()) affected[x.body]=&x;
            }
        }
    if (affected.empty())
    {
        for (const auto& b:all) if (b)
            for (int i=b->first;i<b->end;++i)
                if (b->hasSeed(i)) btHook::fail("inactive TGS seed");
        return;
    }
    for (int j=0;j<pool.size();++j)
    {
        auto& s=pool[j];
        auto it=affected.find(s.m_originalBody);
        if (it==affected.end()) continue;
        auto& x=*it->second;
        x.body->setLinearVelocity(s.m_linearVelocity+s.m_externalForceImpulse+s.m_deltaLinearVelocity);
        x.body->setAngularVelocity(s.m_angularVelocity+s.m_externalTorqueImpulse+s.m_deltaAngularVelocity);
        if (native) x.native.importVelocity(*x.body);
    }
    for (const auto& b:all) if (b)
        for (int i=b->first;i<b->end;++i)
            if (b->hasSeed(i)) b->visit(i,TgsSeed);
    for (auto& item:affected)
    {
        auto& x=*item.second;
        if (native) x.native.publishVelocity(*x.body);
        if (!btConstraintVectorFinite(x.body->getLinearVelocity()) ||
            !btConstraintVectorFinite(x.body->getAngularVelocity()))
            btHook::fail("invalid TGS seed response");
    }
    for (int j=0;j<pool.size();++j)
    {
        auto& s=pool[j];
        if (!affected.count(s.m_originalBody)) continue;
        s.m_deltaLinearVelocity=s.m_originalBody->getLinearVelocity()-s.m_linearVelocity-s.m_externalForceImpulse;
        s.m_deltaAngularVelocity=s.m_originalBody->getAngularVelocity()-s.m_angularVelocity-s.m_externalTorqueImpulse;
    }
}
