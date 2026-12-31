#include "tree_image.hpp"
// This image never owns live application objects. Version and identity checks
// precede any mutation, including synchronization of external link views.
struct btPhysXConstraintLifecycle::TreeImage final : D6TreeSnapshot {
    using Binding=World::Binding;
    struct Saved {
        Binding* binding;
        const btPhysXArticulation* identity;
        btPhysXArticulation tree;
        btPhysXArticulationTgsInput input;
        bool gravity;
        std::vector<btVector3> force,torque;
        std::vector<btScalar> effort;
        explicit Saved(Binding& b):binding(&b),identity(&b.m_tree),tree(b.m_tree),
            input(b.m_input),gravity(b.m_useWorldGravity) {
            force.push_back(b.getBaseForce()); torque.push_back(b.getBaseTorque());
            for(int i=0;i<b.getNumLinks();++i){
                force.push_back(b.getLinkForce(i)); torque.push_back(b.getLinkTorque(i));
                for(int d=0;d<tree.getInboundJoint(i+1)->m_dofCount;++d)
                    effort.push_back(b.getJointTorqueMultiDof(i)[d]);
            }
        }
    };
    std::vector<Saved> saved;
    int rigid,extended,bullet,contact,sweeps;
    btConstraintStatus status,lifeStatus;
    int substep,firstBreak;
    btAlignedObjectArray<btPhysXConstraintBreak> events;
    btAlignedObjectArray<btTypedConstraint*> suspended;
    btAlignedObjectArray<btPhysXActorEvent> advance,sleep,wake;
    btAlignedObjectArray<LinkNotification> notifications;
    explicit TreeImage(World& w):rigid(w.m_rigidRows),extended(w.m_extendedRows),
        bullet(w.m_bulletJointRows),contact(w.m_bulletContactRows),sweeps(w.m_sweeps),status(w.m_status) {
        const auto& l=w.m_lifecycle;
        lifeStatus=l.m_status;substep=l.m_substep;firstBreak=l.m_firstBreak;
        events=l.m_events;suspended=l.m_suspendedCollisionRefs;
        advance=l.m_advance;sleep=l.m_sleep;wake=l.m_wake;notifications=l.m_linkNotifications;
        saved.reserve(w.m_articulations.size());
        for(int i=0;i<w.m_articulations.size();++i)saved.emplace_back(*w.m_articulations[i]);
    }
    static void skipped(World& w,std::vector<const btTypedConstraint*>& out){
        out.clear();
        for(int i=0;i<w.m_joints.size();++i)
            if(!w.m_joints[i]->prepared)out.push_back(w.m_joints[i]->owner);
    }
    bool matches(World& w) const override {
        if(w.m_stepping || w.getConstraintLifecycle().busy() || saved.empty() ||
           w.m_articulations.size()!=int(saved.size()) || w.getNumMultibodies()!=0 ||
           w.getNumMultiBodyConstraints() || w.getDispatcher()->getNumManifolds() ||
           w.getContactRouting().getCpuScene().enabled())return false;
        for(int i=0;i<w.m_articulations.size();++i){
            const auto& s=saved[i]; auto* b=w.m_articulations[i];
            if(b!=s.binding || &b->m_tree!=s.identity ||
               b->m_definitionVersion!=b->m_tree.m_definitionVersion ||
               b->m_definitionVersion!=s.tree.m_definitionVersion ||
               b->m_tree.m_frameVersion!=s.tree.m_frameVersion ||
               b->m_tree.m_cacheGeneration!=s.tree.m_cacheGeneration ||
               b->m_tree.hasFixedBase()!=s.tree.hasFixedBase())return false;
            for(int j=0;j<b->m_colliders.size();++j)
                if(b->m_colliders[j]->getCollisionShape()!=&w.m_emptyShape)return false;
        }
        return true;
    }
    void apply(World& w) const override {
        for(const auto& s:saved){
            auto& b=*s.binding;
            auto& t=b.m_tree;
            b.m_tgs.cancel();
            b.m_input=s.input;b.m_useWorldGravity=s.gravity;
            t.m_state=s.tree.m_state;t.m_linkStates=s.tree.m_linkStates;
            t.m_runtime=s.tree.m_runtime;t.m_jointParameters=s.tree.m_jointParameters;
            t.m_couplings=s.tree.m_couplings;
            t.m_lastStep=s.tree.m_lastStep;t.m_cacheJointForces=s.tree.m_cacheJointForces;
            t.m_cacheLinkForces=s.tree.m_cacheLinkForces;t.m_linkLoads=s.tree.m_linkLoads;
            ++t.m_stateVersion;
            w.sync(b);w.syncRuntime(b);
            b.clearForcesAndTorques();
            b.addBaseForce(s.force[0]);b.addBaseTorque(s.torque[0]);
            size_t slot=0;
            for(int i=0;i<b.getNumLinks();++i){
                b.addLinkForce(i,s.force[i+1]);b.addLinkTorque(i,s.torque[i+1]);
                for(int d=0;d<t.getInboundJoint(i+1)->m_dofCount;++d)
                    b.addJointTorqueMultiDof(i,d,s.effort[slot++]);
            }
        }
        auto& l=w.m_lifecycle;
        l.m_status=lifeStatus;l.m_substep=substep;l.m_firstBreak=firstBreak;
        l.m_events=events;l.m_suspendedCollisionRefs=suspended;
        l.m_advance=advance;l.m_sleep=sleep;l.m_wake=wake;l.m_linkNotifications=notifications;
        w.m_rigidRows=rigid;w.m_extendedRows=extended;w.m_bulletJointRows=bullet;
        w.m_bulletContactRows=contact;w.m_sweeps=sweeps;w.m_status=status;
    }
};
std::shared_ptr<D6TreeSnapshot> D6TreeSnapshot::capture(World& w){
    auto result=std::make_shared<btPhysXConstraintLifecycle::TreeImage>(w);
    return result->matches(w)?result:nullptr;
}
void D6TreeSnapshot::skipped(World& w,std::vector<const btTypedConstraint*>& out){
    btPhysXConstraintLifecycle::TreeImage::skipped(w,out);
}
