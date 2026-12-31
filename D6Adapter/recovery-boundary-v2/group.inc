// Test-worker only. Included before Scene, inside worker.cpp's namespace.
// Target the public call after warm-up. No changes to the source solver or
// to its production dispatch. The second worker is the explicit cleanup
// control from the original PGSFailedGroupTest.
class Failure18 final : public physxbridge::TwoPhasePGS {
    using Base18=physxbridge::TwoPhasePGS;
    struct Trigger18 {};
    physxbridge::TwoPhaseContext& ctx18;
    int calls=0,groups=0,target=0,stage=0,phase=0,code=0;
    bool manual=false,selected=false;
    btSingleConstraintRowSolver generic18=nullptr,normal18=nullptr;
    btRigidBody* body18=nullptr;
    btTypedConstraint* first18=nullptr;
    bool clean18() const {
        return m_tmpSolverBodyPool.size()==0 && m_tmpSolverContactConstraintPool.size()==0 &&
            m_tmpSolverNonContactConstraintPool.size()==0 && m_tmpSolverContactFrictionConstraintPool.size()==0 &&
            m_tmpSolverContactRollingFrictionConstraintPool.size()==0 && m_orderTmpConstraintPool.size()==0 &&
            m_orderNonContactConstraintPool.size()==0 && m_orderFrictionConstraintPool.size()==0 &&
            m_tmpConstraintSizesPool.size()==0 && m_kinematicBodyUniqueIdToSolverBodyTable.size()==0 &&
            m_fixedBodyId==-1 && m_maxOverrideNumSolverIterations==0 && m_leastSquaresResidual==0 &&
            !m_massScaled && !m_useStoredImpulseDelta;
    }
    void trigger18(int where){
        if(selected && stage==where){
            bool refused=false;
            // Real, virtual public mutator in the middle of this solver group.
            // It must reject even without optional whole-step rollback.
            try{ctx18.world->removeConstraint(first18);}
            catch(const std::runtime_error&){refused=true;}
            if(!refused || ctx18.world->getNumConstraints()!=2)
                throw std::runtime_error("L07: unguarded topology");
            throw Trigger18{};
        }
    }
public:
    explicit Failure18(physxbridge::TwoPhaseContext& c):Base18(c),ctx18(c){}
    void begin18(const D6OStep& d){
        if(calls && calls!=2 && groups!=2)
            throw std::runtime_error("L09: expected two separate bridged groups");
        if(calls==2 && (!clean18() || ctx18.inStep || ctx18.preparing || !ctx18.motion.empty()))
            throw std::runtime_error("L09: contaminated retry");
        ctx18.world->getSolverInfo().m_minimumSolverBatchSize=1;
        ++calls;groups=target=stage=phase=code=0;selected=manual=false;first18=nullptr;
        if(calls!=2)return;
        code=d.max_substeps;manual=code/100==2;target=code/10%10;stage=code%10;
        if((code/100!=1 && !manual) || target<1 || target>2 || stage<1 || stage>5)
            throw std::runtime_error("L09: test selector expected");
    }
    btScalar solveGroup(btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
            btTypedConstraint** j,int nj,const btContactSolverInfo& info,btIDebugDraw* draw,btDispatcher* dispatcher) override {
        try{
            if(manual)return btSequentialImpulseConstraintSolver::solveGroup(b,nb,m,nm,j,nj,info,draw,dispatcher);
            return Base18::solveGroup(b,nb,m,nm,j,nj,info,draw,dispatcher);
        }catch(const Trigger18&){
            // Observe at the group boundary, BEFORE world rollback can clean
            // the workspace. Only the control performs explicit cleanup.
            if(manual){
                if(stage!=5 && clean18())throw std::runtime_error("L09: control unexpectedly clean");
                discardFailedStep();
            }
            if(!clean18() || !body18 || body18->getCompanionId()!=-1 ||
                generic18!=getActiveConstraintRowSolverGeneric() || normal18!=getActiveConstraintRowSolverLowerLimit())
                throw std::runtime_error("L09: solver pool, body ID or callback residue");
            char note[96]{};
            std::snprintf(note,sizeof note,"L09_GROUP_CLEAN_%d",code);
            throw std::runtime_error(note);
        }
    }
protected:
    btScalar solveGroupCacheFriendlySetup(btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
            btTypedConstraint** j,int nj,const btContactSolverInfo& info,btIDebugDraw* draw) override {
        selected=false;phase=0;
        const auto rc=Base18::solveGroupCacheFriendlySetup(b,nb,m,nm,j,nj,info,draw);
        if(!nj)return rc; // Bullet may visit an empty native group.
        if(nj!=1 || !j[0]->isEnabled() || !ctx18.find(j[0]) || nm || first18==j[0] || ++groups>2 ||
            m_tmpSolverNonContactConstraintPool.size()!=2 || m_massScaled!=ctx18.allowScaledPgsWarmStart ||
            m_useStoredImpulseDelta!=ctx18.useStoredPgsImpulseDelta)
            throw std::runtime_error("L09: unexpected island, row count or execution mode");
        if(groups==1)first18=j[0];
        selected=groups==target;
        generic18=getActiveConstraintRowSolverGeneric();normal18=getActiveConstraintRowSolverLowerLimit();
        body18=&j[0]->getRigidBodyB();
        bool prepared=false;
        for(int i=0;i<m_tmpSolverBodyPool.size();++i)
            prepared|=m_tmpSolverBodyPool[i].m_originalBody==body18;
        if(!prepared)throw std::runtime_error("L09: target body absent");
        trigger18(1);return rc;
    }
    btScalar solveSingleIteration(int iteration,btCollisionObject** b,int nb,btPersistentManifold** m,int nm,
            btTypedConstraint** j,int nj,const btContactSolverInfo& info,btIDebugDraw* draw) override {
        if(iteration==0)++phase;
        const auto rc=Base18::solveSingleIteration(iteration,b,nb,m,nm,j,nj,info,draw);
        if(iteration==1 && (phase==1 || phase==2))trigger18(phase+1);
        return rc;
    }
    btScalar solveGroupCacheFriendlyFinish(btCollisionObject** b,int nb,const btContactSolverInfo& info) override {
        trigger18(4);
        const auto rc=Base18::solveGroupCacheFriendlyFinish(b,nb,info);
        trigger18(5);
        return rc;
    }
};
