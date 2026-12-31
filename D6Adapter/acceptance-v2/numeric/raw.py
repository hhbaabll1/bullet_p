"""Keep the frozen SDK input vectors and host solver-anchor projection.
Compare every byte from the v2 public API to the projected client's raw batch.
All generated sources go into the disposable consumer build only.
"""
import sys
from pathlib import Path
s=Path(sys.argv[1]).read_text()
def edit(before,after):
    global s
    if s.count(before)!=1:raise ValueError(before)
    s=s.replace(before,after)
s='#include <d6x/api.h>\n#include <cstring>\n'+s
edit('    d6::BulletAdapter adapter(session);','''    d6::BulletAdapter adapter(session);
    D6XApiV2 v{};
    D6XHandle m=0,h=0;
    if (d6x_host_query(D6X_ABI_V2,sizeof v,&v) || v.host_scalar_bytes!=sizeof(btScalar) ||
        v.open(argv[1],std::strlen(argv[1]),&m) || v.acquire(m,D6X_ADVANCED,&h)) return 7;
    unsigned poses=0,count=0;''')
edit('            D6BatchV1 b{};', '''            D6BatchV1 b{},raw{};
            if(v.prepare(h,&in,sizeof in,&raw,sizeof raw,D6PREP_MAX_ROWS)) return 8;''')
edit('            header(i,p,b.count,','''            if(std::memcmp(&b,&raw,sizeof b)) return 9;
            ++poses;count+=raw.count;
            header(i,p,raw.count,''')
edit('const auto& r=b.rows[k];','const auto& r=raw.rows[k];')
edit('    return 0;',r'''    if (v.release(h) || v.close(m) || v.can_unload() || poses!=238 || count!=459) return 10;
    std::fprintf(stderr,"V2 projection matched poses=%u rows=%u scalar=%zu\n",poses,count,sizeof(btScalar));
    return 0;''')
Path(sys.argv[2]).write_text(s)
