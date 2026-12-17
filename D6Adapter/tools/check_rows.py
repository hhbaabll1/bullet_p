#!/usr/bin/env python3
"""Capture actual solver callbacks, compare to the pinned reference and check the evidence."""
import collections
import csv
import hashlib
import json
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

if not __debug__:
    raise SystemExit("Run without -O")
home = Path(__file__).resolve().parents[1]
tag = sys.argv[1]
assert re.fullmatch(r"step13-[A-Za-z0-9_-]+",tag)
build = home/"build"/tag
results = home/"results"/tag
assert build.resolve()==build and results.resolve()==results
out = results/"rows"
out.mkdir()
so = build/"install/prep/lib/libD6Prep.so.1.0.0"
oracle = build/"prep/row_equivalence"

def run(*cmd, log, must_pass=True):
    proc = subprocess.run(cmd,cwd=out,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    (out/log).write_text(proc.stdout)
    if (proc.returncode==0) != must_pass:
        raise RuntimeError(f"Unexpected status {proc.returncode} from {cmd}: {proc.stdout[-900:]}")
    return proc.stdout

pairs=[]
for exe in ("joint_rows","frames"):
    for precision,width in (("float",32),("double",64)):
        key = precision if exe=="joint_rows" else f"frames{width}"
        path=out/(key+".pairs")
        run(build/precision/exe,so,path,log=key+".log")
        count=1510 if exe=="joint_rows" else 32
        assert path.stat().st_size == 8+2492*count
        pairs.append(path)
msg=run(oracle,so,out,*pairs,log="compare.log")
print(msg.strip())
assert "reference=standalone_archive" in msg and "differences=0" in msg

def sha(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()

def table(name):
    with (out/name).open(newline="") as f:
        yield from csv.DictReader(f,delimiter="\t")

source=out/"original.tsv"
external=out/"external.tsv"
assert sha(source)==sha(external)
cases={row["name"]:row for row in table("cases.tsv")}
assert len(cases)*592==(out/"inputs.bin").stat().st_size
groups=collections.defaultdict(collections.Counter)
for name,case in cases.items():
    group=name[:10] if name.startswith("host") else ("matrix" if name.startswith("axes_") else "edge")
    assert case["path"]==("host" if group.startswith("host") else "abi")
    n=int(case["count"])
    assert 0<=n<=20
    accepted=(case["accepted"]=="1")
    assert (case["status"]=="0")==accepted
    groups[group].update(inputs=1,rows=n,zero=int(accepted and n==0),
                         rejected=int(not accepted),full=int(n==20))
assert set(groups)=={"edge","matrix","host32_PGS","host64_PGS","host32_TGS","host64_TGS"}
assert groups["matrix"]["inputs"]==4374 and groups["edge"]["inputs"]==238
assert groups["edge"]["rejected"]==17
for name,group in groups.items():
    if name.startswith("host"):
        assert group["inputs"]==771 and group["rejected"]==0
expected=[(key,i) for key,c in cases.items() for i in range(int(c["count"]))]
kinds=collections.Counter()
ordered=[]
probes={}
flags=0
for row in table("original.tsv"):
    key=row["name"]
    assert len(row)==24
    ordinal=int(row["ordinal"])
    ordered.append((key,ordinal))
    kinds[int(row["kind"])]+=1
    flags|=int(row["flags"])
    if "halfturn_" in key or "_parallel_" in key:
        probes.setdefault(key,[]).append([int(row["angular0."+axis],16) for axis in "xyz"])
assert ordered==expected and set(kinds)==set(range(13)) and flags==127
# Confirm that the named singular and threshold cases actually hit their intended branches.
for stem in ("short_halfturn_","extended_halfturn_","short_slerp_halfturn_","extended_slerp_halfturn_"):
    assert all(probes[stem+"equal"][i][i]==0x34000000 for i in range(3))
    for side in ("below","above"):
        assert all(probes[stem+side][i][i]&0x7fffffff==0x33800000 for i in range(3))
for stem in ("single_y_parallel_","single_z_parallel_"):
    assert not any(x&0x7fffffff for x in probes[stem+"equal"][0])
    assert all(any(x&0x7fffffff for x in probes[stem+side][0]) for side in ("below","above"))
for scale in ("small","unit","large"):
    for mode in ("direction","soft"):
        assert [int(cases[f"radial_{mode}_{scale}_{s}"]["count"]) for s in ("below","equal","above")]==[0,0,1]

# A comparator must reject altered bits and row permutations. Change only
# disposable copies of a recorded pair, leaving both reference trees untouched.
capture=pairs[0].read_bytes()
offset=next(i for i in range(8,len(capture),2492) if struct.unpack_from("<I",capture,i+64+592+8)[0]>=2)
name=capture[offset:offset+64].split(b"\x00")[0].decode()
first=offset+64+592+76
for test in ("onebit","order"):
    modified=bytearray(capture)
    if test=="onebit":
        modified[first]^=1
    else:
        modified[first:first+176]=capture[first+88:first+176]+capture[first:first+88]
    with tempfile.TemporaryDirectory(dir=out) as scratch:
        bad=Path(scratch)/"modified.pairs"
        bad.write_bytes(modified)
        err=run(oracle,so,scratch,bad,*pairs[1:],log=test+".log",must_pass=False)
        assert name+" row=0 field=" in err,err
        if test=="onebit":
            assert "field=linear0.x " in err
        print("rejected "+test+" "+err.strip())
# Pinned from the independent step 4 raw comparison. Catch a drift shared
# by the current oracle and adapter (for example, a changed test corpus).
assert sha(source)=="be70ffac1da06f783d09972761ca2132f955360ff71f14866e439d7b7a0536b7"
summary=dict(groups=groups,rows=len(ordered),fields_per_row=22,field_checks=len(ordered)*22,
             inputs=len(cases),rejected=17,kind_counts=kinds,flags=flags,raw_sha256=sha(source),
             external_sha256=sha(external),differences=0,negative_controls=["onebit","order"])
(out/"summary.json").write_text(json.dumps(summary,indent=2,sort_keys=True)+"\n")
print(f"PASS independent row and capture checks, sha256={sha(source)}")
