"""Only adapt the input/output boundary. Preserve the original solver and verifier."""
import os,difflib,hashlib,shutil
from pathlib import Path
assert __debug__
F,W,R,S=[Path(os.environ[k]) for k in ['F4','W','R','S']]
source=F/'four.cpp'
assert hashlib.sha256(source.read_bytes()).hexdigest()=='ab007579a35c403964049e3913fde5fb658d7ce1aaadf33e5c7eaf2782dc86a1'
base=source.read_text()
q=W/'consumer'
q.mkdir(exist_ok=True)
def change(a,b):
    global t
    assert t.count(a)==1,a
    t=t.replace(a,b)
for extended in (False,True):
    t=base
    change('#include <d6z/host.h>', '#include <d6z/host.h>\n#include <d6space/origin.hpp>')
    change('    World(bool drive=true){','''    std::optional<d6space::Origin> coordinates;
    World(bool drive=true){''')
    change('            p->setFlags(0);', '''            if(!coordinates)coordinates.emplace(d6space::Origin::at(*p));
            coordinates->importBody(*p);
            CHECK(coordinates->worldTransform(p->getCenterOfMassTransform())==tr);
            CHECK(coordinates->worldTransform(p->getInterpolationWorldTransform())==tr);
            p->setFlags(0);''')
    change('        if(reverseMode)neighbours();','''        const auto& origin=*coordinates;
        const auto raw=d;
        d=origin.joint(raw);
        CHECK(origin.worldAnchor(d,0).x==double(offset));
        CHECK(!std::memcmp(&raw.desc.frame[1],&d.desc.frame[1],sizeof(D6Pose)));
        if(reverseMode)neighbours();''')
    change('        for(double q:{x1[0],x1[1],x1[2],','''        for(int k=0;k<3;++k){
            const auto absolute=f.coordinates->position(*f.body[k]);
            CHECK(absolute.x==double(offset)+x1[k] && absolute.y==0 && absolute.z==0);
            x1[k]=absolute.x;
        }
        for(double q:{x1[0],x1[1],x1[2],''')
    if extended:
        # Far XYZ scenes, solver COM not at the origin, X drive anchor below
        # float ULP. Use an independently supplied application origin.
        change('struct World {','''double tx(){return double(offset)*512.;}
double ty(){return double(offset)*-320.;}
double tz(){return double(offset)*192.;}
struct World {''')
        change('tr.setOrigin(btVector3(offset,0,0));','tr.setOrigin(btVector3(tx()+.125,ty()-.375,tz()+.625));')
        change('coordinates.emplace(d6space::Origin::at(*p));','coordinates.emplace(d6space::Point{tx(),ty(),tz()});')
        change('        d=origin.joint(raw);\n        CHECK(origin.worldAnchor(d,0).x==double(offset));','''        d6space::Anchors exact{};
        const double gap=drive ? 1./65536 : 0.;
        exact[0]=d6space::Point{tx()+.125+gap,ty()-.375,tz()+.625};
        d=origin.joint(raw,exact);
        const auto back=origin.worldAnchor(d,0);
        CHECK(back.x==exact[0]->x && back.y==exact[0]->y && back.z==exact[0]->z);
        CHECK(d.desc.frame[0].p.x==.125+gap && a.getCenterOfMassPosition().x()==.125);
        if(offset && drive)CHECK(float(back.x)==float(tx()+.125));''')
        change('d.desc.frame[0].p.x=float(offset);','d.desc.frame[0].p.x=float(tx()+.125+(drive?1./65536:0));')
        change('absolute.x==double(offset)+x1[k] && absolute.y==0 && absolute.z==0','absolute.x==tx()+x1[k] && absolute.y==ty()-.375 && absolute.z==tz()+.625')
        change('x1[0]-offset,x1[1]-offset,x1[2]-offset','x1[0]-tx(),x1[1]-tx(),x1[2]-tx()')
        change('shapeMode=1;offset=0;test(true);','shapeMode=1;for(int x:{0,2048,-2048}){offset=x;test(true);}')
        change('shapeMode,offset,reverseMode,int(switching)','shapeMode,int(tx()),reverseMode,int(switching)')
    name='far' if extended else 'four'
    assert t[t.index('void verify('):t.index('\n}\n',t.index('void verify('))+2] in base
    (q/(name+'.cpp')).write_text(t)
    (R/(name+'.diff')).write_text(''.join(difflib.unified_diff(base.splitlines(True),t.splitlines(True),'original.cpp',name+'.cpp')))
shutil.copyfile(S/'CMakeLists.txt',q/'CMakeLists.txt')
shutil.copyfile(S/'contract.cpp',q/'contract.cpp')
