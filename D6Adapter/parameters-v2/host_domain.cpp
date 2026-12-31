// Use the original standalone object fixture and the SDK's installed headers.
#define main step6_object_regression
#include "objects.cpp"
#undef main
#include "domain.hpp"

int main(int argc,char** argv) try {
    REQUIRE(argc==2);
    OK(d6x_host_query(D6X_ABI_V2,sizeof api,&api));
    OK(api.open(argv[1],uint32_t(std::strlen(argv[1])),&module));
    OK(api.acquire(module,D6X_ADVANCED,&session));
    OK(api.extension(session,D6X_EXT_HOST,D6X_ABI_V2,sizeof host,&host));
    OK(api.extension(session,D6B_EXT_HOST,D6X_ABI_V2,sizeof ext,&ext));
    D6InputV1 base{};OK(api.defaults(session,&base,sizeof base));
    const auto cases=domain14::cases(base.desc);
    unsigned errors=0;
    for(route=D6X_ROUTE_1;route<=D6X_ROUTE_3B;++route){
        World s;
        D6XJointV2 d{};
        d.version=D6X_ABI_V2;d.size=sizeof d;d.id=773;
        d.backend=s.tgs?D6X_TGS:D6X_PGS;d.bodies[1]=s.body;
        d.actor_in_com[0]=d.actor_in_com[1]=d6::identityPose();
        d.frame_space[0]=D6X_FRAME_WORLD;d.frame_space[1]=D6X_FRAME_COM;
        d.desc=base.desc;
        d.desc.axis[0].drive={0,128,8,0,1};d.desc.axis[0].target_velocity=8;
        OK(ext.create_source(session,s.w,&d,sizeof d,&s.j));
        s.connect();s.advance();
        unsigned accept=0,reject=0,unsupported=0;
        for(bool expected:{false,true}){
            for(const auto& c:cases)if(c.accept==expected){
                const auto initial=s.get();
                const auto info=s.info();
                auto next=d;next.desc=c.desc;
                H probe=0;
                auto create=next;create.id=888;
                const auto cr=ext.create_source(session,s.w,&create,sizeof create,&probe);
                if(cr==D6_OK)OK(host.destroy(s.w,probe));else REQUIRE(!probe);
                const auto rc=host.update(s.w,s.j,&next,sizeof next);
                if(c.name=="pair_reduction_1"){
                    // Explicitly unsupported in the host PGS/TGS policy. The
                    // reduction needs the original MLCP opposed-limit context.
                    REQUIRE(expected && cr==D6_UNSUPPORTED && rc==D6_UNSUPPORTED);
                    REQUIRE(same(initial,s.get()) && same(info,s.info()));
                    ++unsupported;
                    continue;
                }
                if((rc==D6_OK)!=expected || (cr==D6_OK)!=expected){
                    ++errors;std::fprintf(stderr,"%s route %u expected %d create %d update %d\n",
                        c.name.c_str(),route,expected,cr,rc);
                    continue;
                }
                if(!expected){
                    ++reject;REQUIRE(same(initial,s.get()) && same(info,s.info()));
                    if(info.batch_valid)s.inspect(D6X_LAST_BATCH);
                }else{
                    ++accept;REQUIRE(s.info().revision==info.revision+1);
                }
            }
        }
        REQUIRE(accept==127 && reject==253 && unsupported==1);
        std::printf("DOMAIN route=%u bytes=%zu accepted=%u rejected=%u unsupported=%u\n",route,sizeof(btScalar),accept,reject,unsupported);
    }
    OK(api.release(session));OK(api.close(module));OK(api.can_unload());
    REQUIRE(errors==0 && cases.size()==381);
    std::printf("DOMAIN PASS %zu cases x 4 routes x create/update\n",cases.size());
    return 0;
} catch(const std::exception& e){std::fprintf(stderr,"route=%u %s\n",route,e.what());return 1;}
