#pragma once
#include "actor_state.hpp"
#include "d6adapter/checkpoint.hpp"
#include <map>
#include <set>

namespace d6 {
#if D6_HOST_BYTES == 8
inline namespace fp64 {
#else
inline namespace fp32 {
#endif
namespace detail {
inline void backendIO(Wire& file,Backend& b) {
    bool tgs=b==Backend::TGS;
    file.io(tgs);
    b=tgs?Backend::TGS:Backend::PGS;
}
inline void impulseIO(Wire& file,ImpulseSample& s) {
    file.io(s.sequence); file.io(s.revision); backendIO(file,s.backend);
    file.io(s.dt); file.io(s.broken);
    for (auto* v:{&s.forceA,&s.forceB,&s.torqueA,&s.torqueB,&s.linearImpulseA,&s.linearImpulseB,
                  &s.angularImpulseA,&s.angularImpulseB,&s.hostLinearImpulse,&s.hostAngularImpulse}) file.io(*v);
    if (!file.good() || s.dt<=0 || s.linearImpulseA!=s.forceA*s.dt || s.linearImpulseB!=s.forceB*s.dt ||
        s.angularImpulseA!=s.torqueA*s.dt || s.angularImpulseB!=s.torqueB*s.dt) file.fail();
}
struct SavedJoint {
    uint64_t id=0,actor[2]={},revision=0,calls=0,completed=0;
    uint32_t slot=0,capacity=0;
    D6Pose offset[2]={};
    Parameters p;
    Backend route=Backend::PGS;
    bool typed=false,enabled=false,broken=false,hasCover=false;
    btQuaternion cover=btQuaternion::getIdentity();
    btScalar force=0,torque=0;
    std::vector<ImpulseSample> history;
    void io(Wire& file,size_t& budget) {
        file.io(id); file.io(slot);
        for (int i=0;i<2;++i) { file.io(actor[i]); file.io(offset[i]); }
        file.io(p); backendIO(file,route);
        file.io(typed); file.io(enabled); file.io(broken);
        file.io(hasCover); file.io(cover);
        file.io(force); file.io(torque);
        file.io(revision); file.io(calls); file.io(completed);
        file.io(capacity);
        uint32_t n=uint32_t(history.size()); file.io(n);
        if (!file.good() || !id || !revision || actor[0]==actor[1] || force<0 || torque<0 ||
            !valid(offset[0]) || !valid(offset[1]) || (hasCover && !p.desc.extended_limits) ||
            btFabs(cover.length2()-1)>btScalar(2e-4) || completed>calls || calls==UINT64_MAX ||
            revision==UINT64_MAX || n>capacity || n>completed || capacity>65536 || capacity>budget)
            return file.fail();
        budget-=capacity;
        for (int i=0;i<2;++i) if ((!actor[i] && !identity(offset[i])) ||
            bool(actor[i])==(p.space[i]==FrameSpace::World)) return file.fail();
        history.resize(n);
        uint64_t previous=0;
        for (uint32_t i=0;i<n;++i) {
            auto& s=history[i];
            impulseIO(file,s);
            if (!file.good() || s.sequence!=completed-n+i+1 || !s.revision ||
                s.revision<previous || s.revision>revision) return file.fail();
            previous=s.revision;
        }
    }
};
inline void frameIO(Wire& file,btTransform& t) {
    btVector3 position=t.getOrigin();
    file.io(position);
    auto& m=t.getBasis();
    for (int i=0;i<3;++i) file.io(m[i]);
    if (!file.good()) return;
    for (int i=0;i<3;++i) {
        if (btFabs(m[i].length2()-1)>1e-4) return file.fail();
        for (int j=0;j<i;++j) if (btFabs(m[i].dot(m[j]))>1e-4) return file.fail();
    }
    if (btFabs(m.determinant()-1)>1e-4) return file.fail();
    t.setOrigin(position);
}
struct SavedLink {
    uint32_t slot=0;
    bool rack=false,enabled=false,suppress=false;
    Backend route=Backend::PGS;
    uint64_t actor[2]={},ref[2]={};
    btConstraintLocalFrame frame[2];
    btTransform offset[2]={btTransform::getIdentity(),btTransform::getIdentity()};
    btConstraintCommonParameters common;
    btAlignedObjectArray<unsigned char> phase;
    void io(Wire& file) {
        file.io(slot); file.io(rack); file.io(enabled); file.io(suppress);
        backendIO(file,route);
        for (int i=0;i<2;++i) {
            file.io(actor[i]); file.io(ref[i]);
            uint32_t space=uint32_t(frame[i].m_space);
            file.io(space);
            if (!file.good() || space>BT_CONSTRAINT_WORLD_FRAME || !ref[i]) return file.fail();
            frame[i].m_space=btConstraintFrameSpace(space);
            frameIO(file,frame[i].m_transform); frameIO(file,offset[i]);
            file.io(common.m_inverseMassScale[i]); file.io(common.m_inverseInertiaScale[i]);
        }
        if (ref[0]==ref[1] || actor[0]==actor[1]) return file.fail();
        file.io(common.m_autoWake); file.io(common.m_enabled); file.io(common.m_collisionEnabled);
        file.io(common.m_outputForce); file.io(common.m_breakForce); file.io(common.m_breakTorque);
        file.blob(phase);
    }
};
struct Graph {
    std::vector<ActorState> actors;
    std::vector<SavedJoint> joints;
    std::vector<SavedLink> links;
    uint32_t hostSlots=0;
    btScalar remainder=0,fixedStep=0;
    bool process(Wire& file) {
        uint32_t nb=uint32_t(actors.size()),nj=uint32_t(joints.size()),nl=uint32_t(links.size());
        file.io(nb); file.io(nj); file.io(nl); file.io(hostSlots);
        file.io(remainder); file.io(fixedStep);
        if (!file.good() || !nb || !nj || nb>65536 || nj>65536 || nl>65536 || hostSlots>1000000 ||
            remainder<0 || fixedStep<0 || (fixedStep>0 && remainder>fixedStep)) return false;
        actors.resize(nb); joints.resize(nj); links.resize(nl);
        std::set<uint64_t> bodies,ids,typed;
        std::set<uint32_t> slots;
        for (auto& a:actors) {
            a.io(file);
            if (!file.good() || !a.id || !bodies.insert(a.id).second) return false;
        }
        const auto validEntry=[&](uint32_t n,const uint64_t* actor) {
            return n<hostSlots+nj+nl && slots.insert(n).second &&
                   (!actor[0] || bodies.count(actor[0])) && (!actor[1] || bodies.count(actor[1]));
        };
        size_t budget=262144;
        for (auto& j:joints) {
            j.io(file,budget);
            if (!file.good() || !ids.insert(j.id).second || !validEntry(j.slot,j.actor)) return false;
            if (j.typed) typed.insert(j.id);
        }
        for (auto& l:links) {
            l.io(file);
            if (!file.good() || !validEntry(l.slot,l.actor) || !typed.count(l.ref[0]) || !typed.count(l.ref[1]))
                return false;
        }
        return file.done();
    }
};
}
}
}
