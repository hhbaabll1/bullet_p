"""Real solver controls. Only the first active pure translation row can take the analytical coefficient override."""
from common import *
import difflib
D=R/'microfinal';D.mkdir();U=W/'microfinal';U.mkdir()
obs=W/'trace'
log=(D/'commands.log').open('x')
def run(args,**kw):
    print(shlex.join(list(map(str,args))),file=log,flush=True)
    z=sp.run(args,cwd=U,**kw)
    if z.returncode:raise RuntimeError((z.returncode,str(z.stderr)[-470:]))
    return z
def patch(f,q):
    (U/f.name).write_text(q)
    (D/(f.name+'.patch')).write_text(''.join(difflib.unified_diff(f.read_text().splitlines(True),q.splitlines(True),str(f),f.name)))
def recipe(obj):
    found=[q for q in (R/'trace/commands.log').read_text().splitlines() if ' -o ' in q and shlex.split(q)[shlex.split(q).index('-o')+1]==str(obs/obj)]
    assert len(found)==1,obj
    return [str(U/Path(x).name) if x.startswith(str(obs)+'/') else x for x in shlex.split(found[0])]
control=r'''
    if(!std::strcmp(c.name,"lock_x_pair") || !std::strcmp(c.name,"limit_pair")){
        c.massA=std::atoi(std::getenv("MASS_A"));c.massB=std::atoi(std::getenv("MASS_B"));
    }
'''
rows=[];ops=[]
active={'lock_x_pair':'1','limit_pair':'9'}
frozen=read(R/'analytic/controls.csv')
for p in ['source','float','double']:
    k=obs/(p+'_kernel.cpp')
    s=k.read_text()
    a=s.index('static btScalar gResolveSingleConstraintRowGeneric_scalar_reference(')
    b=s.index('\n}',a)
    z=s[a:b].replace('c.m_rhs','diagRhs').replace('c.m_jacDiagABInv','diagInv')
    z=sub(z,'const int mode=pairCase?fp_control:0;',r'''const int mode=pairCase?fp_control:0;
    btScalar diagRhs=c.m_rhs, diagInv=c.m_jacDiagABInv;
    if(mode==2048 && fp_frame==(fp_rows==1?1:9) && seq%fp_rows==0){
        if(c.m_cfm!=0 || c.m_contactNormal1.x()!=1 || c.m_contactNormal2.x()!=-1)std::abort();
        diagInv=btScalar(1)/(bodyA.internalGetInvMass().x()+bodyB.internalGetInvMass().x());
        diagRhs=(fp_rows==1?btScalar(3):btScalar(1))*diagInv;
    }''')
    patch(k,s[:a]+z+s[b:])
    m=obs/(p+'_main.cpp');s=m.read_text()
    if p=='source':s=sub(s,'for (const auto& c:finalcase::cases) Scene(c).run(c);','for (auto c:finalcase::cases) {'+control+'Scene(c).run(c);}')
    else:s=sub(s,'void run(const Case& c,Route r) {','void run(Case c,Route r) {'+control)
    patch(m,s)
    # Recompile kernels with contraction disallowed. No fast-math, same host ISA.
    for name in ['_kernel.o','_main.o','.probe']:
        args=recipe(p+name)
        if name=='_kernel.o':args.extend(['-ffp-contract=off','-Wno-maybe-uninitialized'])
        run(args+(['-Wno-maybe-uninitialized'] if name=='_main.o' else []))
    for name,ma,mb in [('base',2,1),('swapped',1,2),('equal1',1,1),('equal2',2,2)]:
        for ctrl in ([0,2048] if p=='double' else [0]):
            phase=U/(p+'-'+name+str(ctrl)+'.csv')
            result=run([U/(p+'.probe')]+([] if p=='source' else [plug,phase]),env=dict(os.environ,MASS_A=str(ma),MASS_B=str(mb),D6DIAG=str(ctrl)),capture_output=True)
            data=result.stderr if p=='source' else phase.read_bytes()
            if name=='base' and not ctrl:
                assert result.stdout==(S/'numeric'/(p+'.csv')).read_bytes() and data==(S/'numeric'/(p+'.phase.csv')).read_bytes()
            model='F64' if ctrl else 'mixed' if p=='double' else 'F32'
            for c,t in active.items():
                key=dict(scene=c,frame=t,masses=name,engine=p,model=model)
                record,=[r for r in csv.reader(io.StringIO(data.decode())) if r[0:3]==[c,t,'0']]
                x=[r for r in csv.reader(io.StringIO(result.stdout.decode())) if r[0] in ['source','v2_phase'] and r[1:3]==[c,t]]
                z=[*record[3:7],x[0][4],x[1][4],x[0][7],x[1][7]]
                ref,=[r for r in frozen if r['scene']==c and r['masses']==name and r['model']==model]
                for f,v in zip('position_rhs velocity_rhs position_total velocity_total xa xb va vb'.split(),z):
                    used=v
                    if f in ('position_rhs','velocity_rhs'):
                        it='1' if f=='position_rhs' else '5'
                        used,=[r[13] for r in csv.reader((U/'steps.csv').open()) if r[:2]==[c,t] and r[3]==it and r[4]=='0']
                    rows.append(dict(**key,field=f,reported=v,measured=used,expected=ref[f],matches=int(float(used)==float(ref[f])),report_matches=int(float(v)==float(ref[f]))))
                for r in csv.reader((U/'steps.csv').open()):
                    if r[:2]==[c,t] and r[4]=='0':
                        ops.append(dict(**key,sweep=r[3],inv=r[12],rhs=r[13],project_a=r[25],subtract_a=r[26],project_b=r[27],subtract_b=r[28],candidate=r[29],stored=r[30],applied=r[31],delta=r[32],va=r[33],vb=r[34]))
table(D/'values.csv',rows);table(D/'sweeps.csv',ops)
assert len(rows)==256 and len(ops)==160
dump(D/'summary.json',dict(checked=len(rows),equal=sum(r['matches'] for r in rows),sweeps=len(ops),reported_equal=sum(r["report_matches"] for r in rows)))
assert all(x['matches'] for x in rows)
diff=[r for r in rows if not r['report_matches']]
assert len(diff)==4 and all(r['scene']=='limit_pair' and r['model']=='F64' and r['field'].endswith('rhs') for r in diff)
print('checked',len(rows),'reported differences in diagnostic F64',len(diff))
