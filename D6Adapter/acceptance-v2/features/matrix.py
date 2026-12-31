"""Offline route audit. Read trial artifacts only, never call the solvers."""
import argparse, csv, json, hashlib, math, itertools, re
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET
from rules import classify, EXTRA

BASE = Path(__file__).resolve().parent
HASHES = {
    '01-capabilities.csv':'192942fa814793c3ba0419235023027c7d0661c9826033b5d5dd5bebe026eeb2',
    '04-acceptance.csv':'cb0a51e798dd657f5399590dd7168957229afd9d526f463525558ef8a5d329d1',
    '05-integration-checks.csv':'a85c667a0ece0390c0cf514f7c67bb798c71d59f2860f060360167fde620a30d',
    'additional-checks.tsv':'c2c54b98bc93f35cf156db97fe78787547af00d38ffae716c1982d867194a3ea'
}
ROUTES = {'原版外部入口':'O','一':'1','二':'2','三 A':'3A','三 B':'3B'}
ENGINE = {'O':'FP32 独立 TwoPhasePGS','1':'外部 D6 + Bullet SI','2':'外部 D6 + 迁入 TGS',
          '3A':'外部 D6 + Bullet SI，交错迁入 TGS','3B':'外部 D6 + 迁入 TGS，交错 Bullet SI'}
def read(p):
    return p.read_text('utf-8-sig')
def csvfile(p):
    with p.open(newline='',encoding='utf-8-sig') as f:
        return list(csv.DictReader(f,delimiter='\t' if p.suffix=='.tsv' else ','))
def write(dest,rows):
    with dest.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def check(ok,why):
    if not ok: raise ValueError(why)
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for block in iter(lambda:stream.read(1<<20), b''):h.update(block)
    return h.hexdigest()
def plan(name):
    p=BASE/'input'/name
    check(hashlib.sha256(p.read_bytes().replace(b'\r\n',b'\n')).hexdigest()==HASHES[name],name+' changed')
    return csvfile(p)

class Audit:
    def __init__(self,root,override=None):
        self.root=root
        self.override=override or {}
        self.proofs={}
        self.files={}
    def path(self,name):
        group,_,tail=name.partition('/')
        p=self.override.get(group,self.root/group)/tail
        if not p.is_file(): raise FileNotFoundError(name)
        if name not in self.files:self.files[name]=digest(p)
        return p
    def add(self,key,rel,text,ok=True):
        check(key not in self.proofs,key+' duplicate')
        self.proofs[key]=dict(id=key,verdict='pass' if ok else 'fail',evidence=rel,detail=text)
    def optional(self,key,rel,fn):
        try:
            text,ok=fn()
            self.add(key,rel,text,ok)
        except FileNotFoundError as e:
            self.add(key,rel,'缺少 '+str(e),False)
            self.proofs[key]['verdict']='missing'
        except (ValueError,KeyError,TypeError,IndexError) as e:
            self.add(key,rel,'证据校验异常 '+str(e),False)
    def xml(self,tab,path,count):
        tests=ET.parse(self.path(path)).findall('testcase')
        names={}
        for t in tests:
            name=t.attrib['name']
            check(name not in names,'duplicate '+name)
            ok=t.get('status')=='run' and not any(t.find(k) is not None for k in ('failure','error','skipped'))
            names[name]=ok
            if tab in ('t','o','h'):
                s=t.findtext('system-out','').strip()
                self.add(tab+':'+name,path+'#'+name,' '.join(s.split())[:260],ok)
        failures=sorted(n for n in names if not names[n])
        self.add(tab,path,f'{len(names)} tests, failures = {failures}',len(names)==count and not failures)
        return names
    def collect(self):
        result=self.xml('t','tree/results.xml',148)
        self.xml('o','original/results.xml',6)
        self.xml('h','history/results.xml',108)
        for n in result:
            if '_float' in n:
                k=n.replace('_float','')
                m=n.replace('_float','_double')
                if m in result:self.add(k,'tree/results.xml#'+n+'+'+m,'双精度与单精度，见 t:'+n+' 和 t:'+m,result[n] and result[m])
        for p in ('float','double'):
            self.xml('host-'+p,'evidence/confirmed/'+p+'/report.xml',1996)
        replay='evidence/replay/commands.json'
        items=json.loads(read(self.path(replay)))
        for x in items:
            if not x['name'].startswith('original/'):continue
            name=x['name'].split('/')[1]
            out='evidence/replay/'+x['name']+'.out'
            short=' '.join(read(self.path(out)).split())[:220]
            self.add('r:'+name,out,short,x['code']==0)
        self.collect_rows()
        self.collect_routes()
        self.collect_special()

    def collect_rows(self):
        entries=csvfile(self.path('tree/rows/cases.tsv'))
        actual='tree/rows/external.tsv'
        source='tree/rows/original.tsv'
        digest_ok=self.files.get(actual) or digest(self.path(actual))
        same=digest_ok==digest(self.path(source))
        with self.path(actual).open('rb') as f: n=sum(1 for _ in f)-1
        oracle=read(self.path('tree/oracle.log'))
        self.add('raw','tree/rows/{original,external}.tsv + tree/oracle.log',oracle.strip(),
                 same and n==51319 and len(entries)==7696 and 'comparisons=1129018' in oracle and 'differences=0' in oracle)
        groups={
            'free':r'free_zero_rows','half':'(short|extended)_.*(halfturn|oblique_dot)_',
            'ext':'extended_twist_', 'swing':'swing_[246]_', 'pyr':r'swing_[246]_pyramid',
            'soft':'swing_[246]_soft_','interval':'interval_', 'radii':'radial_', 'drive':'drive_[012]_locks_',
            'axes':'axes_', 'caps':'capacity_20_', 'neg':'invalid_', 'singular':'single_[yz]_(parallel|ordered)_'}
        for key,pattern in groups.items():
            rec=[r for r in entries if re.match(pattern,r['name'])]
            expected={'free':1,'half':18,'ext':16,'swing':18,'pyr':3,'soft':9,'interval':24,'radii':28,'drive':72,
                      'axes':4374,'caps':2,'neg':17,'singular':12}[key]
            yes=sum(r['accepted']=='1' for r in rec)
            count=sum(int(r['count']) for r in rec)
            self.add('cases:'+key,'tree/rows/cases.tsv#'+pattern,
                     f'{len(rec)} inputs, {yes} accepted, {count} rows',
                     len(rec)==expected and yes==(0 if key=='neg' else expected)
                     and (key!='free' or count==0) and (key!='caps' or count==40))
        info=read(self.path('tree/corpus.log')).strip().splitlines()[-1]
        self.add('corpus','tree/corpus.log',info,'plans=61432' in info and 'differences=0' in info and 'forward_only=8 ' in info)
        for p in ('float','double'):
            log='tree/replay_'+p+'.log'
            info=read(self.path(log)).strip()
            self.add('rows:'+p,log,info,'rows=51319' in info and 'differences=0' in info)
        self.add('loader','tree/provider.dynamic + tree/{float,double}.symbols',
                 '外部构行库未依赖 Bullet 动态库，宿主各有一处步进入口',
                 'Bullet' not in read(self.path('tree/provider.dynamic')) and
                 all(read(self.path('tree/'+p+'.symbols')).count('btDiscreteDynamicsWorld::stepSimulation(')==1 for p in ('float','double')))

    def collect_routes(self):
        def values(rows,k):return {x[k] for x in rows}
        def nonzero(rows,k):return any(math.isfinite(float(x[k])) and float(x[k])!=0 for x in rows)
        for p in ('float','double'):
            def data(name):return csvfile(self.path(f'tree/{name}_{p}.csv'))
            def record(name,fn,msg,ok):
                self.add(f'{name}.{p}',', '.join(f'tree/{z}_{p}.csv' for z in fn.split()),msg,ok)
            for name,count in [('phase_oracle',8396),('one_p2p',3240),('oracle',444),('stored',468)]:
                a=data(name)
                ok=len(a)==count and all(x['pass']=='1' and abs(float(x['worker'])-float(x['host']))<=float(x['tolerance']) for x in a)
                if name in ('phase_oracle','one_p2p'):
                    modes=Counter(x['restart']+x['warm']+x['stored'] for x in a)
                    ok &= set(modes)==set(map(''.join,itertools.product('01',repeat=3)))
                record(name,name,f'{len(a)} values, max abs = {max(abs(float(x["worker"])-float(x["host"])) for x in a):.9g}',ok)
            joints=data('tgs_joints')
            a=data('one_transmission')
            kinds={'Point2Point','Fixed','Hinge','Slider','Generic6Dof','ContactFriction'}
            record('si','one_transmission',f'{len(a)} worlds, {sorted(values(a,"constraint"))}',
                   len(a)==154 and values(a,'constraint')==kinds and {'removed','reverse','load'}<=values(a,'trial'))
            for name in ('one_policy','cross_limits'):
                a=data(name)
                groups=Counter((x['scene'],x['path'],x['erp']) for x in a)
                err=[max(abs(float(x[k])-float(x['ref_'+k])) for x in a) for k in ['x','v']]
                record(name,name,f'{len(a)} samples, max dx={err[0]:.9g}, dv={err[1]:.9g}',len(groups)==18 and
                       set(groups.values())=={64} and values(a,'scene')=={'upper','lower','limit_pair'} and
                       values(a,'erp')=={'0.125','0.375'} and nonzero(a,'native_p') and nonzero(a,'native_v')==(name=='cross_limits') and
                       all(float(x['diagonal'])==.5 for x in a))
            paths=data('paths')
            cache=data('cache_routes')
            feedback=data('life_feedback')
            rollback=data('life_rollback')
            tree=data('tree_endurance')
            fric=data('contact_friction')
            tgs=data('contact_routing')
            for code,route in enumerate(('1','2','3A','3B'),1):
                def select(a,key='route',v=route):return [x for x in a if x[key]==v]
                q=select(paths,v=str(code))
                modes=values(q,'mode')
                record('prepare'+route,'paths',f'route={code}, {len(q)} phase rows, modes={sorted(modes)}',
                       modes==set('0123') and values(q,'status')=={'ok'} and nonzero(q,'total'))
                q=select(cache,v=str(code))
                record('seed'+route,'cache_routes',f'route={code}, {len(q)} records, observed={sum(float(x["observed_seed"])!=0 for x in q)}',
                       nonzero(q,'observed_seed') and nonzero(q,'delta_a') and values(q,'flags')=={'1','3','7'}
                       and all(not float(x['observed_seed']) for x in q if x['flags']=='1'))
                q=select(feedback)
                record('events'+route,'life_feedback',f'route={route}, {len(q)} events, stages={sorted(values(q,"stage"))}',
                       len(q)==16 and values(q,'test')=={'force','torque','masked','offset'} and
                       all(x['broken']==str(int(x['stage']=='break')) for x in q))
                q=select(rollback)
                record('rollback'+route,'life_rollback',f'route={route}, {len(q)} samples',
                       len(q)==6 and values(q,'stage')=={'cancel_post','cancel_second','cold_retry'})
                q=select(tree)
                record('endurance'+route,'tree_endurance',f'route={route}, {len(q)} rows, replay={sorted(values(q,"replay"))}',
                       len(q)==1 and q[0]['steps']=='10240' and q[0]['repeats']=='2' and q[0]['replay']=='exact')
                mixed=str(int(code>=3))
                if route in ('2','3B'):
                    q=select(joints,'mixed',mixed)
                    record('joints'+route,'tgs_joints',f'mixed={mixed}, {len(q)} worlds, {sorted(values(q,"joint"))}',
                           len(q)==64 and values(q,'joint')=={'Distance','Fixed','Revolute','Prismatic','Spherical','BuiltinD6','Gear','RackAndPinion'}
                           and all(int(x['tgs_rows'])>0 and (int(x['si_rows'])>0)==bool(int(mixed)) for x in q))
                    q=select(tgs,'mixed',mixed)
                    record('contact'+route,'contact_routing',f'mixed={mixed}, {len(q)} records, {sorted(values(q,"surface"))}',
                           values(q,'surface')=={'acceleration','belt','ccd','force','hard','platform'} and
                           all(nonzero(q,k) for k in ('normal','twist','ccd_impulse')))
                else:
                    q=select(fric,'cross',mixed)
                    record('contact'+route,'contact_friction',f'cross={mixed}, {len(q)} records, declined={sum(x["status"]!="0" for x in q)}',
                           values(q,'status')=={'0','15'} and {'F03_translate','F04_conveyor','F05_roll_spin','F06_slide_rotated','F07_primary','F08_body'}<=values(q,'test'))


    def collect_special(self):
        self.sdk_keys=set()
        try:
            cases=csvfile(self.path('sdk/cases.csv'))
        except FileNotFoundError:
            cases=[]
        for r in cases:
            key='s:'+r['case']
            self.add(key,'sdk/cases.csv#'+r['case'],f"{r['checks']} checks, {r['failures']} failures "+r['first_error'],
                     r['ctest']=='run' and r['passed']=='1' and int(r['checks'])>0 and int(r['failures'])==0)
            self.sdk_keys.add(key)
        for key in ('A05','A08','A16'):
            def probe():
                line=next((l for l in read(self.path('features/probe.log')).splitlines() if l.startswith(key+' PASS ')),'')
                return line,bool(line)
            self.optional(key,'features/probe.log#'+key,probe)
        where='history/evidence/domain'
        base=where+'/external.csv'
        rec=read(self.path(base)).splitlines()
        eq=read(self.path(where+'/differences.txt'))==''
        self.add('match',base+' + '+where+'/differences.txt',f'{len(rec)} records, no differences={eq}',len(rec)==1606 and eq)
        diag='history/evidence/domain-reduced.csv'
        flags=[x for x in rec+read(self.path(diag)).splitlines() if x.startswith('fallback,')]
        self.add('newton',base+' + '+diag,' | '.join(flags),len(flags)==4 and all(x.endswith(',0') for x in flags))
        def extra(kind):
            sdk=json.loads(read(self.path('sdk/summary.json')))
            if kind=='registry':
                return f'{sdk["sdk_passed"]}/{sdk["sdk_total"]}, failed={sdk["sdk_failed"]}',sdk['sdk_registry_match']
            if kind=='options':
                return 'source defaults and CMake cache',sdk['a14_passed']
            if kind=='continuous':
                q=[sdk['strict_'+n][v] for n in ('native','stored') for v in ('continuous','reconstruction')]
                return f'native, stored (continuous / reconstruction) = {q}',not any(q)
            q=[sdk['strict_near'][k] for k in ('motion','velocity','pose')]
            return f'motion / velocity / pose = {q}, prepared entries see sdk/diagnostics.json',not any(q) and sdk['strict_passed']
        for k in ('registry','options','continuous','near'):
            self.optional(k,'sdk/summary.json',lambda:extra(k))
        def x06():
            a=csvfile(self.path('x06.csv'))
            cov={(x['precision'],x['route'],x['scene'],x['path'],x['erp']) for x in a}
            return f'{len(a)} groups',len(cov)==len(a)==72 and all(x['pass'].lower() in ('true','1','pass') for x in a)
        self.optional('limits','x06.csv',x06)
        measured=csvfile(self.path('boundary/summary.csv'))
        check(len(measured)==72,'contact probe count')
        for route in ['2','3B']:
            for key in ['F06','F07','F08']:
                group=[x for x in measured if x['route']==route and x['id']==key]
                check(len({(v['host'],v['native'],v['option']) for v in group})==len(group)==12,key)
                if key=='F06':
                    check(all(v['observation']=='changed' for v in group if v['option']=='3'),'friction positive control')
                    group=[v for v in group if v['option']!='3']
                result=Counter(v['observation'] for v in group)
                self.add('probe-'+key+'-'+route,'boundary/summary.csv#'+key+'-'+route,str(dict(result)),result['changed']==len(group))
        stages=csvfile(self.path('numeric/phase-deltas.csv'))
        sync=csvfile(self.path('numeric/sync/comparison.csv'))
        check(len(stages)==5376 and len(sync)==1152,'stage field count')
        for loc in ['position','velocity']:
            bad=[x for x in stages if x['field'].startswith(loc) and x['inside']=='0']
            matched=[x for x in sync if x['field'].startswith(loc) and x['sync_pass']=='0']
            self.add('rhs-'+loc,'numeric/phase-deltas.csv#'+loc,
                     str(len(bad))+' outside, synchronized failed fields='+str(len(matched)),not (bad or matched))
        for group in ['sdk','checked-sdk']:
            ext=json.loads(read(self.path(group+'/summary.json')))
            self.add('function-'+group,group+'/summary.json',str(ext['sdk_failed']),ext['sdk_passed']==145)
        for p in ('float','double'):
            num=json.loads(read(self.path('numeric/summary.json')))
            for n in ['v2_phase/source','v2_pgs/sdk_pgs','v2_tgs/sdk_tgs']:
                q=num['comparisons'][p+'/'+n]
                self.add('trajectory-'+p+'-'+n,'numeric/comparisons.csv#'+p+'/'+n,str(q),q['passed']==q['cases']==12)
        def hostpaths(p):
            roots='paths/'+p+'/'
            b=json.loads(read(self.path(roots+'base/summary.json')))
            c=csvfile(self.path(roots+'complex/comparisons.csv'))
            out=[(x['scene'],x['pair']) for x in c if x['passed']!='True']
            return f'{p}, base uniform misses={b["uniform_total_misses"]}, complex misses={out}',(
                b['scenes']==33 and not b['uniform_total_misses'] and len({(x['scene'],x['pair']) for x in c})==36 and not out)
        for p in ('float','double'):
            self.optional('paths-'+p,'paths/'+p+'/{base/summary.json,complex/comparisons.csv}',lambda:hostpaths(p))

    def verdict(self,ids,scope,note):
        names=[]
        for key in ids.split():
            if key.endswith('*'):
                names.extend(key[:-1]+'.'+p for p in ('float','double'))
            else:names.append(key)
        check(len(names) or scope in ('不适用','另阶段','未验'),(scope,note))
        fail=[]
        missing=[]
        for k in names:
            if k not in self.proofs and k.startswith('s:'):
                self.add(k,'sdk/cases.csv#'+k[2:],'缺少原版注册或执行证据',False)
                self.proofs[k]['verdict']='missing'
            if k not in self.proofs:
                raise ValueError('undefined evidence '+k)
            if self.proofs[k]['verdict']=='missing':missing.append(k)
            if self.proofs[k]['verdict']=='fail':fail.append(k)
        if missing:
            scope='缺证'
            note+='。缺少 '+'、'.join(missing)
        if fail:
            scope='有差异'
            note+='。未通过 '+'、'.join(fail)
        return scope,' '.join(dict.fromkeys(names)),note

    def report(self,out):
        caps=plan('01-capabilities.csv')
        by_id={c['编号']:c for c in caps}
        full=plan('04-acceptance.csv')
        check(len(full)==540 and len(by_id)==len(caps)==108 and
              {(r['编号'],r['目标路由']) for r in full}==set(itertools.product(by_id,ROUTES)),'capability cross product')
        for r in full:
            ident=r['编号']
            mode=ROUTES[r['目标路由']]
            c=by_id[ident]
            check(r['能力']==c['能力'] and r['实施及核验步骤']==c['实施及核验步骤'],ident)
            fate,keys,note=classify(ident,mode)
            if mode in ('2','3B') and ident in ('F06','F07','F08'):
                fate='部分'
                keys='probe-'+ident+'-'+mode+' contact_routing'
                note='带载外部 D6 与 TGS PATCH 接触。切换 Bullet '+{'F06':'各向异性滑动','F07':'滚动及其各向异性','F08':'陀螺力'}[ident]+'后，未观察到对应运动变化。不能据此认定支持原版 PGS 选项'
            if ident in ('S04','S05') and mode=='1':
                keys+=' rhs-'+('position' if ident=='S04' else 'velocity')
                note+='。共同的宿主双阶段核心还测了双刚体自由演进。限位与锁定的双精度 RHS 有偏差，逐帧同步输入另列'
            if ident=='H01' and mode=='O':
                keys+=' function-sdk function-checked-sdk'
                note+='。两种 Linux 构建的真实失败与注册完整性分列。Windows Checked 未验'
            state,refs,why=self.verdict(keys,fate,note)
            r['适用性']={'不适用':'不适用','另阶段':'另阶段'}.get(fate,'原版独立' if mode=='O' else '宿主')
            r['本轮状态']=state
            r['实际后端及开关']=engine(ident,mode) if refs else '—'
            r['正例证据']=refs
            r['拒绝或回退检查']=why if state in ('有差异','部分','缺证','未验') else '见证据样本，无额外拒绝推论' if refs else '—'
            r['偏差与理由']=why
            r['复测记录']='evidence.csv'
            r['顺序19']='是' if '19' in r['实施及核验步骤'].split(' / ') else '否'
            r['原始基线条件']=c['原始基线条件']
            r['检查方法']=c['检查方法']
            r['来源']=c['原版文件或开关']
        check(sum(r['顺序19']=='是' for r in full)==300,'step 19 scope')
        write(out/'acceptance.csv',full)
        stats={r['目标路由']:dict(Counter(x['本轮状态'] for x in full if x['目标路由']==r['目标路由'])) for r in full}
        summary=dict(coverage_rows=len(full),capabilities=len(caps),step19=60,routes=stats)
        for filename,fam,source in [('integration.csv','X','05-integration-checks.csv'),('additional.csv','A','additional-checks.tsv')]:
            table=plan(source)
            check(len(table)==16 and {x['编号'] for x in table}=={f'{fam}{i:02d}' for i in range(1,17)},filename)
            for r in table:
                fate,keys,why=EXTRA[r['编号']]
                state,refs,note=self.verdict(keys,fate,why)
                r['本轮结果']=state
                r['证据目录']=refs
                r['边界与差异']=note
            write(out/filename,table)
            summary[fam]=dict(Counter(r['本轮结果'] for r in table))
        write(out/'evidence.csv',list(self.proofs.values()))
        write(out/'boundaries.csv',[self.proofs[k] for k in ('t','o','h','host-float','host-double','paths-float','paths-double','continuous','near','newton','match')])
        write(out/'inputs.csv',[dict(path=k,sha256=v) for k,v in sorted(self.files.items())])
        summary['failed']=[k for k,v in self.proofs.items() if v['verdict']=='fail']
        summary['missing']=[k for k,v in self.proofs.items() if v['verdict']=='missing']
        summary['source_files']=len(self.files)
        summary['sdk_cases']=len(self.sdk_keys)
        summary['status']='incomplete' if summary['failed'] or summary['missing'] or any(r['本轮状态'] in ('部分','缺证','未验') for r in full) else 'scoped'
        (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n','utf-8')
        (out/'README.md').write_bytes((BASE/'README.md').read_bytes())
        print(json.dumps(summary,ensure_ascii=False))

def engine(key,mode):
    if mode=='O' and key in ('P06','H05'):return '独立 PGS、TwoPhaseMLCP 配矩阵 PGS 或 Newton'
    if mode=='O' and key=='H04':return '独立应用程序和受控求解组'
    if mode=='O' and key in ('H01','H02','H03'):return '原版 Linux SDK Release 与 D6 原仓直跑'
    if mode in ('1','3A') and key.startswith('S'):return ENGINE[mode]+'，选用双阶段扩展'
    return ENGINE[mode]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('results',type=Path)
    root=ap.parse_args().results.resolve(strict=True)
    out=root/'features'
    out.mkdir(exist_ok=True)
    audit=Audit(root)
    audit.collect()
    audit.report(out)
if __name__=='__main__':main()
