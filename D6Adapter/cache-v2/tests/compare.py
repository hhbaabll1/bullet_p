"""Run the frozen prepared-matrix scenarios with the public cache enabled."""
from pathlib import Path
import sys
s=Path(sys.argv[1]).read_text()
def add(key,more):
    global s
    if s.count(key)!=1:raise ValueError(key)
    s=s.replace(key,more+key)
s='#include <d6c/host.h>\n'+s
add('struct Scene {','''D6CHostV2 cache{};
FILE* decisions=nullptr;
unsigned admitted=0,declined=0,forward=0,seeds=0,rows=0;
''')
add('    CHECK(mapping.trace_bytes==',r'''    OK(api.extension(session,D6C_EXT_HOST,D6C_ABI_V2,sizeof cache,&cache));
    CHECK(argc==3);decisions=std::fopen((std::string(argv[2])+".decisions.csv").c_str(),"w");CHECK(decisions);
    std::fprintf(decisions,"route,mode,fixture,native,cpu,transform,first_capture,second_history,admission,second_capture,active,position_seeds,velocity_seeds,nonzero\n");
''')
add('        D6KTraceV2 data{};','''        D6COptionsV2 options{D6C_ABI_V2,sizeof options,7,
            D6_REUSE_ALLOW_SCALED|D6_REUSE_ALLOW_MIXED|D6_REUSE_ALLOW_PREPARED|
            D6_REUSE_ALLOW_BASIS_CHANGE|D6_REUSE_ALLOW_MOVING|D6_REUSE_ALLOW_MOVING_MIXED};
        if(observe)OK(cache.configure(w,j,&options,sizeof options));
''')
add('        return state;',r'''        if(observe){
            D6CSnapshotV2 snap{};D6CReportV2 d{};
            OK(cache.snapshot(w,j,&snap,sizeof snap));OK(cache.report(w,j,&d,sizeof d));
            CHECK(!d.had_history && !d.position_seed_rows && !d.velocity_seed_rows);
            CHECK(d.route==route && d.active_count==trace.result.active_count);
            CHECK(!std::memcmp(&snap.map,&trace.result,sizeof snap.map));
            D6CacheV1 prev{};
            auto first=d.capture;auto transform=snap.map.transform_status;
            const bool valid=d.capture==D6_REUSE_READY;
            CHECK(host.impulses(w,j,D6X_READ_REUSABLE,&prev,sizeof prev)==(valid?int(D6_OK):int(D6X_NO_SAMPLE)));
            if(snap.map.transform_status){CHECK(!valid && first==D6_REUSE_TRANSFORM_MISMATCH);++forward;}
            OK(backend.step(w,&step,sizeof step,&j,1,&data,sizeof data,1));
            OK(cache.snapshot(w,j,&snap,sizeof snap));OK(cache.report(w,j,&d,sizeof d));
            CHECK(!std::memcmp(&snap.map,&trace.result,sizeof snap.map));
            CHECK(d.had_history==unsigned(valid));
            std::fprintf(decisions,"%u,%u,%u,%u,%u,%u,%d,%u,%d,%d,%u,%u,%u,%u\n",route,mode,fixture,native,cpu,transform,first,
                d.had_history,d.admission,d.capture,d.active_count,d.position_seed_rows,d.velocity_seed_rows,d.nonzero_seed_rows);
            if(valid){
                D6CandidateV1 expect{};D6ReuseResult why=-1;
                OK(policy.predict(session,&prev,sizeof prev,&snap.plan,sizeof snap.plan,&d.context,sizeof d.context,
                    &expect,sizeof expect,&why));
                CHECK(why==d.admission && (why==D6_REUSE_READY || why==D6_REUSE_ROW_SEMANTICS_CHANGED));
                if(why==D6_REUSE_READY){
                    CHECK(!std::memcmp(&expect,&d.candidate,sizeof expect));
                    ++admitted;
                }
            }else CHECK(d.admission==D6_REUSE_TRANSFORM_MISMATCH);
            if(d.admission!=D6_REUSE_READY)++declined;
            const unsigned mask=d.admission==D6_REUSE_READY?(1u<<d.active_count)-1:0;
            CHECK((d.position_seed_rows|d.velocity_seed_rows)==mask);
            for(unsigned a=0;a<d.active_count;++a){
                if(d.nonzero_seed_rows&(1u<<a))++seeds;
                CHECK(d.seed[a]>=data.rows[a].lower && d.seed[a]<=data.rows[a].upper);
                ++rows;
            }
        }
''')
add('    OK(api.release(session));',r'''    CHECK(!std::ferror(decisions) && !std::fclose(decisions));
    CHECK(admitted==130 && declined==78 && forward==26 && rows==988 && seeds==494);
    std::printf("CACHE MATRIX PASS admitted=%u declined=%u forward=%u rows=%u nonzero=%u\n",admitted,declined,forward,rows,seeds);
''')
Path(sys.argv[2]).write_text(s)
