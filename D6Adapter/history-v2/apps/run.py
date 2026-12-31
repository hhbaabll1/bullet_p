#!/usr/bin/env python3
"""Launch pinned application workers in separate processes, without a Bullet ABI crossing."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

# Step 01 captured the two hip traces on stdout and these six traces on stderr.
TRACES = {
    "MicroDuckLeftHip-bullet": "1106ad0eee9cae8493840ece3b3221356cf67900c1777de84ed164fbfb7ed240",
    "MicroDuckLeftHip-d6": "95ebaaa3eb7ad1b33ee685cf9ebaeddef3f876204ed5ee43d34cc1a765a91776",
    "BulletChainDemo": "89542a5363cb8b2901803864bed625ace1649669c47cedea9d0672043762c08c",
    "BulletMotorDemo": "0daeac97a0ca861a6087964066fd3133d81a8fa730adb04bad7ee7dd6d7e2903",
    "BulletGroundMotorDemo": "90f0b3bfcae8d5c32ad33fe69dfd4f911b829eb480fbec5b217a1f9f074bc71e",
    "MigratedChainDemo": "e214f41ef366341fc70fb7a947aacf9ad5ada0996acce70d42a87536ac54b5c4",
    "MigratedMotorDemo": "e51edfc495e2abefd4780ce558677ddaaa157610b021e4a1c3a8037aa2af2530",
    "MigratedGroundMotorDemo": "c279929eef16d773bcba64529c80fa9f9759d5c794db1cd4ee303118f0faba95",
}
EXTERNAL = {
    "model": "MicroDuckFullModelTest", "runtime": "MicroDuckRuntime",
    "bench": "MicroDuckHd1910Bench", "full": "FullHd1910Runtime",
    "contact": "MicroDuckContactStages", "walk": "MicroDuckWalkingCandidate",
}
def check(ok,message):
    if not ok:
        raise ValueError(message)

def digest(data):
    return hashlib.sha256(data).hexdigest()

class Runner:
    def __init__(self,args):
        self.args=args
        self.dest=args.output.resolve()
        self.dest.mkdir(parents=True,exist_ok=True)
        self.workers=args.workers.resolve()
        self.records=[]

    def run(self,name,worker,argv,expected=0,commands=None):
        exe=self.workers/worker
        cmd=list(map(str,[exe,*argv]))
        run=subprocess.run(cmd,cwd=self.dest,input=commands or b"",capture_output=True,timeout=self.args.timeout)
        combined=run.stdout+run.stderr
        (self.dest/(name+".log")).write_bytes(combined)
        self.records.append(dict(case=name,argv=cmd,exit=run.returncode,
                                 binary=digest(exe.read_bytes()),log=digest(combined)))
        check(run.returncode==expected,f"{name} returned {run.returncode}, expected {expected}\n"+
              combined.decode(errors="replace")[-1800:])
        return combined.decode("utf-8",errors="replace")

    def frozen(self):
        for name,expected in TRACES.items():
            if name.startswith("Micro"):
                backend=name.split("-")[-1]
                log=self.run(name,"MicroDuckLeftHipTest",["--backend",backend])
                check("PASS backend="+backend in log and "solver_executed=1" in log,name)
                token="btPhysXD6LimitConstraint::finalizeSolverRow" if backend=="d6" else "btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyIterations"
                check(token in log,name)
            else:
                log=self.run(name,name,["--headless","--check","--steps=1536"])
                backend="migrated" if name.startswith("Migrated") else "bullet"
                check("route="+backend+" steps=1536" in log and "renderer=headless" in log,name)
                if "Ground" in name:
                    check("normal_impulse=" in log and "tangent_impulse=" in log,name)
            check(self.records[-1]["log"]==expected,"Step 01 trace differs: "+name)
        print("APPS FROZEN PASS original_outputs=8 left_hip=2 rendered_headless=6")

    def hinge(self):
        for route in ("bullet","d6","d6-guard"):
            dest=self.dest/(route+".csv")
            guard=route=="d6-guard"
            log=self.run(route,"ContactHingeStage",["--backend",route,"--output",dest],3 if guard else 0)
            with dest.open() as file:
                rows=list(csv.DictReader(file))
            if guard:
                check(not rows and log.count("solver_groups=0")==2 and "initial=gap" in log and
                      "initial=penetrating" in log,"Contact guard did not reject both initial states")
                continue
            fields=dict(t.split("=",1) for t in log.split() if "=" in t)
            path="TwoPhaseWorld/TwoPhasePGS/btPhysXD6LimitConstraint" if route=="d6" else \
                "btDiscreteDynamicsWorld/btSequentialImpulseConstraintSolver/btHingeConstraint"
            groups=int(fields["mixed_groups"])
            check(fields["route"]==path and fields["fallback"]=="0" and groups>0 and
                  int(fields["mixed_phase_starts"])==groups*(2 if route=="d6" else 1),"Mixed phase count")
            check(len(rows)==200 and all(int(row["step"])==i and all(math.isfinite(float(v)) for v in row.values())
                  for i,row in enumerate(rows,1)),"Invalid hinge trajectory")
            check(float(fields["total_normal_impulse_ns"])>0 and int(fields["tangent_rows"])>0 and
                  int(fields["loaded_steps"])==sum(int(row["loaded_l"]) for row in rows)>0,"Unloaded hinge")
        print("APPS HINGE PASS backends=2 steps=400 guards=2")

    def walking(self):
        log=self.run("walking","WalkingProbe",[])
        print(log,end="")
        check("WALKING PROBE PASS" in log and log.count("walking synthetic=1")==10 and
              "servo synthetic=1" in log,"Incomplete synthetic solver probe")

    def external(self):
        a=self.args
        mode=a.suite
        check(a.backend is not None,"Explicit --backend bullet or d6 required")
        needs=["model_dir"]
        if mode in ("bench","full","walk"):needs+=["params"]
        if mode=="bench":needs+=["oracle_dir"]
        if mode in ("contact","full","walk"):needs+=["initial"]
        if mode in ("walk","contact"):needs+=["foot_data"]
        if mode=="full":needs+=["targets"]
        if mode=="walk":
            if a.profile!="passive":needs+=["commands"]
            if a.profile in ("baseline","active","passive"):needs+=["recovery_dir"]
            check(a.profile!="reference" or a.backend=="d6","reference requires d6")
            check(a.profile!="mjcf-dantzig" or a.backend=="bullet","mjcf-dantzig requires bullet")
            check(a.profile!="passive" or a.pose in ("prone","supine"),"Passive recovery requires prone or supine")
        missing=[k for k in needs if not getattr(a,k)]
        check(not missing,"Missing inputs: "+", ".join("--"+k.replace("_","-") for k in missing))
        for k in needs:
            p=getattr(a,k).resolve()
            setattr(a,k,p)
            check(p.is_dir() if k.endswith("_dir") or k=="foot_data" else p.is_file(),"Missing input: "+str(p))
        for asset in ("model.urdf","reference.tsv"):
            check((a.model_dir/asset).is_file(),"Missing model input "+asset)
        opts=["--backend",a.backend,"--model-dir",a.model_dir]
        commands=None
        if mode=="bench":
            opts+=["--params",a.params,"--oracle-dir",a.oracle_dir,"--output",self.dest,"--mode",a.mode]
        if mode=="full":
            opts+=["--params",a.params,"--initial",a.initial,"--output",self.dest,"--targets",a.targets]
        if mode=="contact":
            opts[2:2]=["--stage",a.stage]
            opts+=["--data-dir",a.foot_data,"--home",a.initial,"--output",self.dest/"trajectory.csv"]
        if mode=="walk":
            opts+=["--foot-data",a.foot_data,"--initial",a.initial,"--params",a.params,
                   "--armature",a.armature.resolve() if a.armature else "",
                   "--output",self.dest]
            check(a.armature and a.armature.is_file(),"Missing input --armature")
            if a.profile=="passive":
                opts+=["--recovery-dir",a.recovery_dir,"--recovery-pose",a.pose,"--recovery-steps",a.steps]
            else:
                commands=a.commands.read_bytes()
                check(commands.strip(),"Empty command stream")
                if a.profile in ("active","baseline"):
                    opts+=["--active-recovery-dir",a.recovery_dir,"--active-recovery-pose",a.pose]
                    if a.profile=="baseline":opts+=["--backend-baseline","1"]
                if a.profile!="baseline":
                    opts+=["--contact-activation","nonpositive"]
                    if a.backend=="d6" and a.profile!="active":opts+=["--d6-contact-solve",a.profile]
                    if a.backend=="bullet" and a.profile in ("active","mjcf-dantzig"):
                        opts+=["--bullet-contact-profile","mjcf-dantzig"]
        log=self.run(mode+"-"+a.backend,EXTERNAL[mode],opts,commands=commands)
        print(log,end="")

    def requirements(self):
        for suite,worker in EXTERNAL.items():
            check((self.workers/worker).is_file(),"Worker absent: "+worker)
            for backend in ("bullet","d6"):
                name=suite+"-"+backend
                cmd=[sys.executable,"-B",__file__,suite,"--workers",str(self.workers),
                     "--backend",backend,"--output",str(self.dest/name)]
                result=subprocess.run(cmd,input=b"",capture_output=True,timeout=12)
                check(result.returncode==2 and b"Missing inputs: --model-dir" in result.stderr,
                      "Expected missing-input rejection "+name)
                self.records.append(dict(case=name,exit=2,reason=result.stderr.decode().strip()))
        print("APPS REQUIREMENTS PASS conditional_workers=6 missing_asset_rejections=12")

    def execute(self):
        mode=self.args.suite
        if mode in EXTERNAL:
            self.external()
        else:
            getattr(self,mode)()
        (self.dest/"manifest.json").write_text(json.dumps(self.records,indent=2,sort_keys=True)+"\n")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite",choices=["frozen","hinge","walking","requirements",*EXTERNAL])
    parser.add_argument("--workers",default=Path(__file__).resolve().parent.parent/"libexec"/"d6-history-apps",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--backend",choices=["bullet","d6"])
    parser.add_argument("--timeout",default=180,type=int)
    for key in ("model-dir","initial","params","foot-data","armature","commands","targets","oracle-dir","recovery-dir"):
        parser.add_argument("--"+key,type=Path)
    parser.add_argument("--mode",choices=["passive","replay","servo"],default="servo")
    parser.add_argument("--stage",choices=["foot","stand"],default="foot")
    parser.add_argument("--profile",choices=["pgs","reference","mjcf-dantzig","active","passive","baseline"],default="pgs")
    parser.add_argument("--pose",choices=["home","prone","supine"],default="home")
    parser.add_argument("--steps",type=int,default=400)
    args=parser.parse_args()
    try:
        Runner(args).execute()
    except (ValueError,KeyError,OSError,subprocess.SubprocessError) as ex:
        print(str(ex),file=sys.stderr)
        return 2
    return 0

if __name__=="__main__":
    sys.exit(main())
