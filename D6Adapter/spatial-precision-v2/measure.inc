// The pinned Run, including all six drives, loads, stepping and diagnostics,
// appears above. No coordinate is re-initialized after creation.
using LD=long double;
struct V {
    LD x,y,z;
    V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
    V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
    V operator*(LD n)const{return {x*n,y*n,z*n};}
    V cross(V b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
    LD peak()const{
        REQUIRE_FP(std::isfinite(x)&&std::isfinite(y)&&std::isfinite(z));
        return std::max({std::abs(x),std::abs(y),std::abs(z)});
    }
};
struct Body {
    V pos,v,w,u;LD s;
    Body(const Record& row,int i){
        auto p=row.data.data()+i*13;
        pos={p[0],p[3],p[6]};v={p[1],p[4],p[7]};w={p[2],p[5],p[8]};
        u={p[9],p[10],p[11]};s=p[12];
        LD f=1/std::sqrt(s*s+u.x*u.x+u.y*u.y+u.z*u.z);
        u=u*f;s*=f;
    }
    V rotate(V a,bool back=false)const{
        auto t=u.cross(a)*2;
        return a+t*(back?-s:s)+u.cross(t);
    }
    LD angle(Body b)const{
        LD q=std::abs(s*b.s+u.x*b.u.x+u.y*b.u.y+u.z*b.u.z);
        V a=(b.u*s-u*b.s)-u.cross(b.u);
        return 2*std::atan2(std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z),q);
    }
};
struct Joint {
    V d,g,v,local;
    Joint(const Record& r,int i,int parent){
        Body a(r,parent),b(r,i);
        V ra=a.rotate({LD(i-parent),.1f,-.15f}),rb=b.rotate({0,.1f,-.15f});
        d=b.pos-a.pos;g=d+(rb-ra);local=a.rotate(g,true);
        v=(b.v+b.w.cross(rb))-(a.v+a.w.cross(ra));
    }
};
struct Trace {
    std::vector<Record> rows;
    LD drift=0,raw=0,diagnosis=0,signal=0;
    long long p=0,v=0,nz=0;
};
Trace simulate(Runtime& a,Case c,V change){
    Run w(a,c);Trace t;
    std::vector<V> integral(c.n+1);
    Record start;
    for(int i=0;i<=c.n;++i){
        auto& b=*w.bodies[i];
        auto pose=b.getCenterOfMassTransform();
        pose.setOrigin(btVector3(double(i+change.x),double(change.y),double(change.z)));
        b.setCenterOfMassTransform(pose);b.setInterpolationWorldTransform(pose);
        start.state(b.getCenterOfMassPosition(),b.getLinearVelocity(),b.getAngularVelocity(),b.getOrientation());
    }
    for(int j=0;j<40;++j){
        w.step();
        Record r;w.read(r);
        t.p+=r.p;t.v+=r.v;t.nz+=r.nz;
        const auto& pre=j?t.rows.back():start;
        std::vector<bool> seen(c.n);
        for(int i=1;i<=c.n;++i){
            D6VTraceV2 tr{};auto id=w.joints[i-1];
            SUCCESS(a.motion.read(w.w,id,&tr,sizeof tr));
            const auto& x=tr.paired.phase;
            REQUIRE_FP(tr.body[1].valid && x.completed==unsigned(j+1) && x.count==6);
            auto* pv=x.position_linear[1];
            integral[i]=integral[i]+V{pv[0],pv[1],pv[2]}*LD(dt);
            t.drift=std::max(t.drift,((Body(r,i).pos-change)-V{LD(i),0,0}-integral[i]).peak());
            const int parent=c.chain?i-1:0;
            const Joint h(pre,i,parent);
            t.signal=std::max(t.signal,h.g.peak());
            if(spatialMode){
                D6ZInfoV2 z{};SUCCESS(a.spatial.read(w.w,id,&z,sizeof z));
                REQUIRE_FP(z.mode==spatialMode && z.source_count==6 && z.active_count==6 &&
                  z.completed==x.completed && z.order<unsigned(c.n) && !seen[z.order]);
                seen[z.order]=true;
                t.diagnosis=std::max(t.diagnosis,(V{z.gap[0],z.gap[1],z.gap[2]}-h.g).peak());
                t.raw=std::max(t.raw,(V{z.error[0],z.error[1],z.error[2]}+h.local).peak());
                for(int k=0;k<3;++k){
                    const auto& b=tr.body[1];REQUIRE_FP(b.after[k]==w.bodies[i]->getCenterOfMassPosition()[k]);
                    if(spatialMode==D6Z_GRID32){
                        volatile float increment=float(pv[k])*float(dt);
                        REQUIRE_FP(b.after[k]==double(float(b.before[k])+increment));
                    }
                }
            }
        }
        t.rows.push_back(std::move(r));
    }
    w.close();return t;
}
struct Diff {
    LD position=0,relative=0,anchor=0,local=0,v=0,w=0,angle=0,anchorV=0,pImpulse=0,vImpulse=0;
    int seeds=0;
    void compare(const Trace& ref,const Trace& next,int n,bool chain,V shift,int prefix=0){
        for(int k=0;k<40;++k){
            const auto& a=ref.rows.at(k);const auto& b=next.rows.at(k);
            if(!prefix)seeds+=(a.ready!=b.ready || a.p!=b.p || a.v!=b.v || a.nz!=b.nz);
            for(int i=1;i<=(prefix?prefix:n);++i){
                const Body l(a,i),r(b,i);
                position=std::max(position,((r.pos-shift)-l.pos).peak());
                v=std::max(v,(l.v-r.v).peak());w=std::max(w,(l.w-r.w).peak());
                angle=std::max(angle,l.angle(r));
                const int parent=chain?i-1:0;
                const Joint j(a,i,parent),h(b,i,parent);
                relative=std::max(relative,(j.d-h.d).peak());
                anchor=std::max(anchor,(j.g-h.g).peak());local=std::max(local,(j.local-h.local).peak());
                anchorV=std::max(anchorV,(j.v-h.v).peak());
                for(int z=0;z<12;++z){
                    LD dx=std::abs(LD(a.data[13*((prefix?prefix:n)+1)+(i-1)*12+z])-b.data[13*(n+1)+(i-1)*12+z]);
                    LD& target=(z%2)?vImpulse:pImpulse;target=std::max(target,dx);
                }
            }
        }
    }
    void report(FILE* f,Case c,int id,const char* kind,V shift,const Trace& t){
        std::fprintf(f,"%d,%s,%d,%s,%d,%d,%d,%.0Lf,%.0Lf,%.0Lf,%d,%lld,%lld,%lld",id,kind,c.n,c.chain?"chain":"islands",c.scaled,c.mixed,c.mode,shift.x,shift.y,shift.z,seeds,t.p,t.v,t.nz);
        for(auto x:{position,relative,anchor,local,v,w,angle,anchorV,pImpulse,vImpulse,t.drift,t.raw,t.diagnosis,t.signal}){
            REQUIRE_FP(std::isfinite(x));std::fprintf(f,",%.17Lg",x);
        }
        std::fprintf(f,"\n");
    }
};
Trace original(const char* dir,int n,int id){
    FILE* f=std::fopen((std::string(dir)+"/"+std::to_string(id)+".bin").c_str(),"rb");REQUIRE_FP(f);
    Trace t;
    for(int i=0;i<40;++i){
        Record r;int counters[4];REQUIRE_FP(std::fread(counters,4,4,f)==4);
        r.ready=counters[0];r.p=counters[1];r.v=counters[2];r.nz=counters[3];
        r.data.resize(25*n+13);
        REQUIRE_FP(std::fread(r.data.data(),8,r.data.size(),f)==r.data.size());
        for(double x:r.data)REQUIRE_FP(std::isfinite(x));
        t.rows.push_back(std::move(r));
    }
    REQUIRE_FP(std::fgetc(f)==EOF);std::fclose(f);return t;
}
}
int main(int argc,char** argv)try{
    using namespace fixed;
    REQUIRE_FP(argc==6);
    rowPolicy=unsigned(std::atoi(argv[3]));spatialMode=unsigned(std::atoi(argv[4]));
    Runtime a;a.init(argv[1],"-",false);
    FILE* f=std::fopen(argv[2],"w");REQUIRE_FP(f);
    std::fprintf(f,"id,comparison,n,topology,scaled,improved,mode,x,y,z,seed_frames,p_seeds,v_seeds,nonzero,position,relative,anchor_world,anchor_local,speed,omega,angle,anchor_speed,p_impulse,v_impulse,integral,raw_error,gap_error,signal\n");
    int i=0;
    for(int chain:{0,1})for(int scaled:{0,1})for(int sl:{0,1})for(int m:{0,1,2,3}){
        Trace single;
        for(int n:{1,8,32,64,128,256}){
            Case c{n,chain,sl,scaled,m};
            const auto base=simulate(a,c,{});
            auto compare=[&](const Trace& left,const Trace& right,const char* label,V shift,int prefix=0){
                Diff d;d.compare(left,right,n,chain,shift,prefix);d.report(f,c,i,label,shift,right);
            };
            compare(original(argv[5],n,i),base,"original",{});
            if(!chain){
                if(n==1)single=base;
                else compare(single,base,"isolated",{},1);
            }
            if(spatialMode!=D6Z_GRID32){
                for(V shift:{V{2048,-512,256},V{-2048,512,-256},V{LD(128-n),0,0}}){
                    if(!shift.peak())continue;
                    compare(base,simulate(a,c,shift),"translation",shift);
                }
            }
            ++i;
        }
        std::fflush(f);
    }
    a.finish();REQUIRE_FP(!std::fclose(f));return 0;
}catch(const std::exception& e){std::fprintf(stderr,"large %s\n",e.what());return 1;}
