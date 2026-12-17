#include <d6adapter/adapter.hpp>
#include <dlfcn.h>
#include <cstdio>
#include <cstring>
#include <thread>
#include <atomic>
#include <vector>

#define CHECK(e) do { if(!(e)) {std::fprintf(stderr,"%d: %s\n",__LINE__,#e);return 1;} } while (0)
static bool mapped(const char* path) {
    void* h=dlopen(path,RTLD_NOW|RTLD_NOLOAD);
    if (!h) return false;
    dlclose(h); // RTLD_NOLOAD also acquires a reference.
    return true;
}

int main(int argc,char** argv) {
    CHECK(argc==10);
    const char* lib=argv[1];
    d6::Module mod;
    d6::Session s;
    D6InputV1 x={};
    D6BatchV1 batch={};
    CHECK(mod.close()==D6_NOT_LOADED && !mod.loaded() && !mapped(lib));
    CHECK(mod.acquire(s)==D6_NOT_LOADED && s.defaults(x)==D6_NOT_LOADED);
    CHECK(s.prepare(x,batch)==D6_NOT_LOADED);
    CHECK(mod.open(nullptr)==D6_INVALID && mod.open("relative.so")==D6_INVALID);
    CHECK(mod.open("/d6-nonexistent/path/provider.so")==D6_OPEN_FAILED);
    for(int i=2;i<9;++i) {
        CHECK(mod.open(argv[i])==(i==2?D6_ENTRY_MISSING:D6_ABI_MISMATCH));
        CHECK(!mod.loaded() && !mapped(argv[i]));
    }
    CHECK(mod.open(argv[9])==D6_OK && mod.acquire(s)==D6_OK);
    batch.count=9;
    CHECK(s.prepare(x,batch)==D6_CAPACITY && batch.count==9);
    s.reset();
    CHECK(mod.close()==D6_OK && !mapped(argv[9]));
    for (int cycle=0;cycle<64;++cycle) {
        CHECK(mod.open(lib)==D6_OK && mod.loaded() && mapped(lib));
        CHECK(!dlsym(RTLD_DEFAULT,D6PREP_ENTRY));
        CHECK(mod.open(lib)==D6_BUSY && mod.acquire(s)==D6_OK && mod.acquire(s)==D6_BUSY);
        CHECK(s.defaults(x)==D6_OK);
        CHECK(d6::shaderFlags(x.desc)==BT_PX_DRIVE_LIMITS_ARE_FORCES);
        x.desc.limits_are_forces=0; x.desc.extended_limits=1;
        CHECK(d6::shaderFlags(x.desc)==BT_PX_ENABLE_EXTENDED_LIMITS);
        x.desc.axis[0].drive.stiffness=20;
        x.desc.axis[0].drive.damping=3;
        x.desc.axis[0].drive.output_force=1;
        x.desc.axis[0].drive.acceleration=1;
        x.desc.axis[1].motion=x.desc.axis[2].motion=D6_LOCKED;
        x.desc.angular_locked=7;
        x.desc.frame[0].p.x=.125f; x.desc.frame[1].p.y=.25f;
        x.body[1].p.x=.5f; x.desc.mass_scale.angular1=.3f;
        CHECK(s.prepare(x,batch,6)==D6_OK && batch.count==6);
        CHECK(batch.rows[0].kind==D6_ROW_DRIVE && batch.rows[0].axis==0);
        CHECK(batch.rows[0].flags==(D6_SPRING|D6_ACCELERATION|D6_OUTPUT_FORCE|D6_DRIVE_LIMIT));
        CHECK(batch.anchor[0].x==.125f && batch.anchor[1].y==.25f && batch.body0_world_offset.x==.5f);
        {
            d6::BulletAdapter adapter(s);
            s.reset();
            CHECK(mod.close()==D6_BUSY && mapped(lib));
            btPhysX1DConstraint rows[20];
            btPhysXConstraintInvMassScale mass;
            btVector3 o,a,b;
            rows[0].geometricError=77;
            CHECK(adapter.prepare(x,rows,5,mass,o,a,b,batch)==D6_CAPACITY && rows[0].geometricError==77);
            CHECK(adapter.prepare(x,rows,20,mass,o,a,b,batch)==D6_OK);
            CHECK(mass.angular1==btScalar(.3f) && rows[0].stiffness==20 && rows[0].damping==3);
            CHECK(rows[0].linear1.x()==batch.rows[0].linear1.x && o.x()==.5f && b.y()==.25f);
            x.desc.allow_small_scaled_response=1;
            CHECK(adapter.prepare(x,rows,20,mass,o,a,b,batch)==D6_UNSUPPORTED);
        }
        CHECK(mod.close()==D6_OK && !mapped(lib) && !mod.loaded());
        CHECK(s.prepare(x,batch)==D6_NOT_LOADED);
    }
    d6::Module second;
    CHECK(second.open(lib)==D6_OK);
    {
        d6::Module scoped;
        CHECK(scoped.open(lib)==D6_OK && scoped.acquire(s)==D6_OK);
    }
    CHECK(second.close()==D6_OK && mapped(lib));
    CHECK(s.defaults(x)==D6_OK && s.prepare(x,batch)==D6_OK);
    s.reset();
    CHECK(!mapped(lib));
    CHECK(mod.open(lib)==D6_OK && mod.acquire(s)==D6_OK);
    std::atomic<int> errors(0);
    std::vector<std::thread> jobs;
    for (int j=0;j<4;++j) jobs.emplace_back([&mod,&errors](){
        d6::Session task;
        D6InputV1 in;
        D6BatchV1 out;
        if (mod.acquire(task)!=D6_OK || task.defaults(in)!=D6_OK) { ++errors;return; }
        in.desc.angular_locked=7;
        for (int i=0;i<500;++i) if (task.prepare(in,out)!=D6_OK || out.count!=3) ++errors;
    });
    CHECK(mod.close()==D6_BUSY);
    for (auto& job:jobs) job.join();
    s.reset();
    CHECK(errors==0 && mod.close()==D6_OK && !mapped(lib));
    std::printf("scalar=%zu unload_reload=64 concurrent_calls=2000 negative_providers=8\n",sizeof(btScalar));
}
