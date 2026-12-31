// A source-slot to current-slot bijection, not an inference from poses or names.
// Actor ids in D6L start at 1 (0 denotes the fixed world); slots start at 0.
struct Reorder {
    std::vector<uint32_t> body,peer,invBody,invPeer;
    static bool permutation(const uint32_t* p,size_t n,std::vector<uint32_t>& f,std::vector<uint32_t>& inv){
        if(!p || !n)return false;
        inv.assign(n,UINT32_MAX);f.assign(p,p+n);
        for(uint32_t i=0;i<n;++i){
            if(f[i]>=n || inv[f[i]]!=UINT32_MAX)return false;
            inv[f[i]]=i;
        }
        return true;
    }
    template<class T>static void order(std::vector<T>& v,const std::vector<uint32_t>& from){
        std::vector<T> copy;
        copy.reserve(v.size());
        for(auto src:from)copy.emplace_back(std::move(v[src]));
        v.swap(copy);
    }
    void remap(Image& img,bool toArchive) const {
        const auto& from=toArchive?body:invBody;
        const auto& slots=toArchive?invPeer:peer;
        const auto& labels=toArchive?invBody:body;
        auto reindex=[&](uint64_t& id){if(id)id=uint64_t(labels.at(id-1))+1;};
        order(img.bodies,from);order(img.graphics,from);order(img.actors,from);
        order(img.peers,toArchive?peer:invPeer);
        for(size_t i=0;i<img.actors.size();++i)img.actors[i].id=i+1;
        for(auto& p:img.peers)for(auto& e:p.endpoints)reindex(e);
        for(auto& m:img.motors){
            m.joint.slot=slots.at(m.joint.slot);
            for(auto& e:m.joint.actor)reindex(e);
        }
        std::sort(img.motors.begin(),img.motors.end(),[](const MotorState& a,const MotorState& b){
            return a.joint.slot<b.joint.slot;
        });
    }
};
D6Status restoreMapped(H w,const char* path,const uint32_t* b,uint32_t nb,const uint32_t* p,uint32_t np){
    if(!path || !*path || !b || !p)return D6_INVALID;
    return visit(w,[&](Context& c)->D6Status{
        if(c.quarantined)return D6_INTERNAL;
        if(nb!=uint32_t(c.world.getNumCollisionObjects()) || np!=uint32_t(c.world.getNumConstraints()))return D6_INVALID;
        Reorder map;
        if(!Reorder::permutation(b,nb,map.body,map.invBody) || !Reorder::permutation(p,np,map.peer,map.invPeer))return D6_INVALID;
        Wire wire;
        if(!wire.load(path))return D6_INVALID;
        Image candidate;
        if(auto rc=candidate.capture(c))return rc;
        map.remap(candidate,true);
        if(!candidate.io(wire,true))return D6_INVALID;
        map.remap(candidate,false);
        if(!candidate.matches(c))return D6_INVALID;
        Image undo;
        if(auto rc=undo.capture(c))return rc;
        if(candidate.resume(c)){
            // Finite SI scans are order dependent. Publish the archived
            // constraint order only after complete restoration. The object
            // array, allocation, endpoint bindings and stable handles stay put.
            for(uint32_t i=0;i<np;++i)
                Access::constraintAt(c.world,int(i),candidate.peers[map.peer[i]].identity);
            return D6_OK;
        }
        if(!undo.resume(c)){++c.life.failed;c.quarantined=true;return D6_INTERNAL;}
        return D6_INVALID;
    });
}
