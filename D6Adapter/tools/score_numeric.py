#!/usr/bin/env python3
"""Read independent captures. Keep default Bullet SI, ERP=1 control and cross-solver observations distinct."""
import csv
import json
import math
import sys
from pathlib import Path

if not __debug__:
    raise SystemExit("run without -O")
dest=Path(sys.argv[1])
labels="free lock_x lock_twist drive_x drive_twist interval locked6 distance twist_range cone pyramid swing slerp split_swing".split()
cases="free lock_x lock_x_pair lock_twist lock_twist_pair drive_x drive_x_pair drive_twist drive_twist_pair upper lower limit_pair".split()
limits=cases[-3:]
fields="dx_m dangle_rad dv_m_s domega_rad_s".split()
tolerance=(1e-5,1e-5,1e-4,1e-4)

def raw(name):
    records={}
    for line in csv.reader((dest/(name+".rows")).open()):
        i,p,k=map(int,line[:3])
        key=(i,p,k)
        v=list(map(float,line[3:]))
        assert key not in records and len(v)==(14 if k==-1 else 20)
        assert all(map(math.isfinite,v))
        records[key]=v
    order=[]
    for i in range(len(labels)):
        for p in range(-8,9):
            n=records[i,p,-1][0]
            assert n==int(n) and 0<=n<=20
            order.extend((i,p,k) for k in range(-1,int(n)))
    assert order==list(records)
    return records

def trajectories(name,engines):
    data={e:{} for e in engines}
    for engine,k,f,b,x,q,w,v,o in csv.reader((dest/(name+".csv")).open()):
        state=list(map(float,(x,q,w,v,o)))
        assert all(map(math.isfinite,state))
        x,q,w,v,o=state
        assert abs(q*q+w*w-1)<1e-5
        key=(k,int(f),int(b))
        assert key not in data[engine]
        data[engine][key]=(x,2*math.atan2(q,w),v,o)
    for e,d in data.items():
        sequence=limits if e.endswith("erp1") else cases
        assert list(d)==[(k,i,j) for k in sequence for i in range(1,33) for j in [0,1]]
        for k in sequence:
            for f in range(1,33):
                a,b=d[k,f,0],d[k,f,1]
                if not k.endswith("pair"):
                    assert max(map(abs,a))<1e-6
                if k=="free":
                    assert abs(b[0]-f/128)<1e-6 and abs(b[3]+1)<1e-4
                if k.startswith("lock_"):
                    j=3 if "twist" in k else 2
                    assert abs(a[j]-b[j])<1e-4
                    assert abs(b[j]-(.5 if k=="lock_twist_pair" else 0))<1e-4
                if k in ["drive_x","drive_x_pair","drive_twist"]:
                    assert abs((b[2] if "x" in k else -b[3])-f/8)<1e-4
                if k=="drive_twist_pair":
                    assert abs(a[3]+b[3])<1e-4 and a[3]>0 and b[3]<0
                    if f==32: assert 3.9<a[3]<=4.001
                if k in limits:
                    assert abs(b[0]-a[0])<=.06251
                    if f==32: assert abs(abs(b[0]-a[0])-.0625)<.0002
    return data

sdk=raw("sdk")
ref=trajectories("sdk",["sdk_pgs","sdk_tgs"])
ref.update(trajectories("source",["source"]))
report=dict(poses=17*len(labels),raw_rows=len(sdk)-17*len(labels),fields=sum(map(len,sdk.values())),
            cases=cases,tolerances=dict(zip(fields,tolerance)),samples=sum(map(len,ref.values())),comparisons={})
assert report["raw_rows"]==459
rows=[]
pairs=[]
def compare(a,b,engines,precision,subset,role):
    tag=precision+"/"+a+"/"+b
    result=dict(cases=len(subset),role=role,outside=[],maxima=[0.]*4)
    for k in subset:
        err=[0.]*4
        at=[0]*4
        for i in range(1,33):
            for j in [0,1]:
                for l,(x,y) in enumerate(zip(engines[a][k,i,j],engines[b][k,i,j])):
                    delta=abs(math.remainder(x-y,2*math.pi) if l==1 else x-y)
                    if delta>err[l]:err[l],at[l]=delta,i
        good=all(x<=y for x,y in zip(err,tolerance))
        if not good: result["outside"].append(k)
        result["maxima"]=list(map(max,result["maxima"],err))
        pairs.append([precision,a,b,k,role,int(good),*err,*at])
    report["comparisons"][tag]=result
    if role in ("same_backend","sdk_tgs","control","source_sdk"):
        assert not result["outside"],(tag,result)
    elif role=="default_si":
        assert result["outside"]==limits,(tag,result)
        assert result["maxima"][0]<.013 and result["maxima"][2]<.6
    else:
        assert role=="cross_solver"

compare("source","sdk_pgs",ref,"fp32",cases,"source_sdk")
for m in ["float","double"]:
    actual=raw(m)
    assert list(actual)==list(sdk)
    for i,label in enumerate(labels):
        keys=[k for k in sdk if k[0]==i]
        errors=[abs(x-y) for k in keys for x,y in zip(sdk[k],actual[k])]
        rows.append([m,label,17,len(keys)-17,len(errors),sum(x!=0 for x in errors),max(errors)])
        assert not any(errors),(m,label,max(errors))
    data=trajectories(m,["ext_pgs","ext_tgs","builtin_pgs","builtin_tgs","ext_erp1","builtin_erp1"])
    report["samples"]+=sum(map(len,data.values()))
    data.update(ref)
    for route in ("pgs","tgs","erp1"):
        subset=limits if route=="erp1" else cases
        e="ext_"+route
        compare(e,"builtin_"+route,data,m,subset,"same_backend")
        compare(e,"sdk_tgs" if route=="tgs" else "sdk_pgs",data,m,subset,
                dict(tgs="sdk_tgs",pgs="default_si",erp1="control")[route])
        compare(e,"source",data,m,subset,dict(tgs="cross_solver",pgs="default_si",erp1="control")[route])
for name,cols,values in (
    ("rows",["precision","probe","inputs","rows","fields","different","max_delta"],rows),
    ("comparisons",["precision","engine","reference","case","role","inside",*fields,
                    *["frame_"+f for f in fields]],pairs)):
    with (dest/(name+".csv")).open("w",newline="") as out:
        writer=csv.writer(out)
        writer.writerow(cols)
        writer.writerows(values)
report.update(raw_differences=0,slices=len(pairs))
(dest/"summary.json").write_text(json.dumps(report,indent=2)+"\n")
print("NUMERICAL CHECKS PASSED. Default Bullet SI has three recorded limit deviations per host precision.")
print("sdk inputs / raw rows / rigid body samples",report["poses"],report["raw_rows"],report["samples"])
