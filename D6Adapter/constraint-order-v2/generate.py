"""Use the frozen inputs. Only opt in at step boundaries, after actual registration."""
from pathlib import Path
import os,hashlib,difflib,shutil
assert __debug__
W,R,W4,R22,S=[Path(os.environ[k]) for k in 'W R W4 R22 S'.split()]
q=W/'consumer'
q.mkdir(exist_ok=True)
def edit(a,b):
    global t
    assert t.count(a)==1,a
    t=t.replace(a,b)
for name,digest in [
    ('raw','ab007579a35c403964049e3913fde5fb658d7ce1aaadf33e5c7eaf2782dc86a1'),
    ('four','3a8f2fda0befca239a9d4439c23a016b04f731892b8271522e855376a7b10992'),
    ('far','62262d79c94916b1baefa8cf07b61d690477f2045a395e4e71986d09f58d28f7'),
    ('order4','4fab6c66185c9eec74b84e7c2e11302e339dfa2cd139779923823cb2bbc5c2d0'),
    ('order16','6588cd9a464e20279fff8fe4e0d1075edaf5dbe6ea51092f4990de0fa12aaadc')]:
    source=(R22/'controls' if name.startswith('order') else W4/'consumer')/(name+'.cpp')
    if name=="raw":source=Path(os.environ["F4"])/"four.cpp"
    assert hashlib.sha256(source.read_bytes()).hexdigest()==digest
    t=source.read_text()
    edit('#include <d6z/host.h>', '#include <d6z/host.h>\n#include <d6order/scope.hpp>\n#include <cstdlib>\n#include <optional>')
    edit('    int prepared[3]{},written[3]{};', '''    int prepared[3]{},written[3]{};
    unsigned first[2]{};
    std::vector<const btTypedConstraint*> registry;
    btDiscreteDynamicsWorld* sim=nullptr;''')
    edit('            unsigned o=unsigned(r.key.owner)-1;', '''            unsigned o=unsigned(r.key.owner)-1;
            if(i==0 && e.kind==BT_HOOK_BEFORE){
                CHECK(sim && sim->getNumConstraints()==int(registry.size()));
                for(int k=0;k<int(registry.size());++k)CHECK(registry[k]==sim->getConstraint(k));
                if(!first[!si])first[!si]=o+1;
            }''')
    edit('        const int steps=watch?', '''        std::vector<d6order::Key> keys;
        obs.sim=&sim;
        int sequence=0;
        for(int k=0;k<sim.getNumConstraints();++k){
            auto* ptr=sim.getConstraint(k);
            unsigned tag=(ptr==f.owner?1u:ptr==&f.point?2u:ptr==&f.fixed?3u:0u);
            CHECK(tag);
            sequence=10*sequence+int(tag);
            keys.push_back({ptr,tag});
            obs.registry.push_back(ptr);
        }
        if(!switching || stepNo==1){
            CHECK(sim.getConstraint(reverseMode ? sim.getNumConstraints()-1 : 0)==f.owner);
            if(watch)CHECK(sim.getNumConstraints()>1);
        }
        std::optional<d6order::Scope> order;
        if(!std::getenv("D6_ORDER_OFF"))order.emplace(sim,keys);
        const int steps=watch?''')
    edit('        OK(call.rc);CHECK(steps==1 && sim.getTgsStatus().isOk());','''        OK(call.rc);CHECK(steps==1 && sim.getTgsStatus().isOk());
        CHECK(sim.getNumConstraints()==int(obs.registry.size()));
        for(int k=0;k<sim.getNumConstraints();++k)CHECK(sim.getConstraint(k)==obs.registry[k]);
        if(order){
            auto& a=order->counts;
            CHECK(!a.stale && (physx()?a.mixed==1:a.discrete==1));
            if(watch)std::printf("registry,%d,%d,%d,%d,%d,%u,%u,%llu,%llu,%llu\\n",id,stepNo,route,reverseMode,sequence,
                obs.first[0],obs.first[1],(unsigned long long)a.islands,(unsigned long long)a.discrete,(unsigned long long)a.mixed);
        }''')
    original=source.read_text()
    assert original[original.index('    World(bool drive'):original.index('using Log=')] in t
    assert original[original.index('void verify('):original.index('struct World {') if name!='far' else original.index('double tx()')] in t
    (q/(name+'.cpp')).write_text(t)
    (R/(name+'.diff')).write_text(''.join(difflib.unified_diff(original.splitlines(True),t.splitlines(True),'before/'+source.name,'after/'+source.name)))
for n in ['CMakeLists.txt','contract.cpp']:
    shutil.copyfile(S/n,q/n)
