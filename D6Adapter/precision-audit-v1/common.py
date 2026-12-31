from pathlib import Path
import sys,os,json,subprocess as sp,shlex,csv,hashlib,re,math,io
if not __debug__:raise RuntimeError('assertions required')
W,R=map(lambda s:Path(s).resolve(),sys.argv[1:3])
A=Path('/home/ai/wangky/physics/D6Adapter')
P=A/'performance-v2'
B=A/'build/d6-external-v2-step20-20261219-0346/release'
M=A/'results/d6-external-v2-step20-20261219-0346'
T=A/'build/d6-external-v2-step21-20261219-0428'
S=A/'results/d6-external-v2-step21-20261219-0428'
F=A/'build/step01-20261215-122702-3tByYx'
plug=T/'tree/install/lib/libD6Build.so.2'
assert W.parent==A/'build' and R.parent==A/'results' and W.name==R.name
def sha(b):return hashlib.sha256(b).hexdigest()
def read(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def table(p,rows):
    with p.open('x',encoding='utf8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def dump(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def sub(s,a,b):
    if s.count(a)!=1:raise RuntimeError(('expected one occurrence',s.count(a),a))
    return s.replace(a,b)
