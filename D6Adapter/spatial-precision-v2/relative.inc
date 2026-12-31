// Work around the two absolute float translations in the source row ABI.
// Change the origin of EACH body to its joint anchor for construction only.
// Restore the covectors to COM space BEFORE scaling, sorting or projection.
namespace {
struct PairGeometry {
    btVector3 x[2],r[2],p[2],gap;
    PairGeometry(const Endpoint* ends,const D6InputV1& in){
        for(int k=0;k<2;++k){
            const auto& t=poseOf(ends[k]);
            x[k]=t.getOrigin();
            r[k]=t.getBasis()*detail::vec(in.desc.frame[k].p);
            p[k]=x[k]+r[k];
        }
        gap=(x[1]-x[0])+(r[1]-r[0]);
    }
    btVector3 arm(int k) const {return k?r[1]:(x[1]-x[0])+r[1];}
    D6Status source(const Session& session,const D6InputV1& in,D6BatchV1& raw) const {
        D6InputV1 local=in;
        local.body[0].p={};
        local.body[1].p=detail::pack(gap);
        if(!detail::finite(local.body[1].p))return D6_INVALID;
        for(auto& frame:local.desc.frame)frame.p={};
        if(auto rc=ProviderAccess::write(session,local,raw,D6PREP_MAX_ROWS))return rc;
        if(raw.count>D6PREP_MAX_ROWS)return D6_CAPACITY;
        for(unsigned i=0;i<raw.count;++i){
            auto& row=raw.rows[i];
            if(row.flags&D6_ANGULAR)continue;
            // The provider's A lock term includes the simultaneous correction
            // for all locked axes. Preserve it in the change of reference point.
            const auto u=detail::vec(row.linear0),v=detail::vec(row.linear1);
            row.angular0=detail::pack(detail::vec(row.angular0)+r[0].cross(u));
            row.angular1=detail::pack(detail::vec(row.angular1)+r[1].cross(v));
            if(!detail::finite(row.angular0)||!detail::finite(row.angular1))return D6_INVALID;
        }
        for(int k=0;k<2;++k){
            raw.anchor[k]=detail::pack(p[k]);
            if(!detail::finite(raw.anchor[k]))return D6_INVALID;
        }
        raw.body0_world_offset=detail::pack(arm(0));
        return detail::finite(raw.body0_world_offset)?D6_OK:D6_INVALID;
    }
    btVector3 correction(const D6InputV1& in,unsigned locked) const {
        btVector3 c(0,0,0);
        if(locked&7){
            const btMatrix3x3 m(detail::quat(in.body[0].q)*detail::quat(in.desc.frame[0].q));
            for(int i=0;i<3;++i)if(locked&(1u<<i)){
                const auto a=m.getColumn(i);
                c-=a*a.dot(gap);
            }
        }
        return c;
    }
};
}
