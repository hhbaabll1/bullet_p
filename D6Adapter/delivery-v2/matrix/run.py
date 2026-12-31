#!/usr/bin/env python3
"""Offline evidence review for the Step 21 release. No solver or prior verdict is modified."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path


ROUTES = {"原版外部入口": "original", "一": "1", "二": "2", "三 A": "3A", "三 B": "3B"}
ALL = tuple(ROUTES.values())
HOST = ALL[1:]
PASS, PART, DIFF, NA = "受测通过", "部分", "有差异", "不适用"
LABELS = {
    "rebuild": "外部工程复建与注册测试", "clients": "从交付目录独立编译和使用",
    "abi": "版本、输入容量、缺库及标志拒绝", "precision": "转换范围与极值",
    "reload": "活动拒卸、释放及重载", "capability": "能力查询与不支持请求拒绝",
    "origins": "原版构行来源", "paired": "分别禁用两个构行来源的反证",
    "off": "宿主唯一性及关闭模块", "standalone": "独立工作进程与种子",
    "baseline_demo": "原生及桥接 D6 驱动与锁定示例", "profile":"原仓分段剖析开关与物理签名",
    "history": "历史求解入口",
    "hashes": "原项目及输入完整性", "numeric": "原版严格数值对照", "performance": "性能复核",
}


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        data = list(csv.DictReader(f))
    check(data and all(None not in r and None not in r.values() for r in data), path)
    return data


def dump(path, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def count(rows, field):
    return dict(Counter(row[field] for row in rows))


def review(root, current_file, out):
    current = load(current_file)
    check(isinstance(current, dict), "current.json must be an object")
    evidence = {}

    def source(key):
        path = root / key
        if key not in evidence:
            check(path.is_file() and path.stat().st_size, f"empty or missing {key}")
            evidence[key] = hashlib.sha256(path.read_bytes()).hexdigest()
        return path

    def refs(*paths):
        for path in paths:
            source(path)
        return " | ".join(paths)

    f19 = "step19/features/"
    old = load(source("step19/gate.json"))
    features = read_csv(source(f19 + "acceptance.csv"))
    checks = read_csv(source(f19 + "integration.csv"))
    details = read_csv(source(f19 + "additional.csv"))
    records = read_csv(source(f19 + "evidence.csv"))
    ids = {r["id"] for r in records}
    check(len(ids) == len(records), "duplicate historical evidence id")
    for rows, key in [(features, "正例证据"), (checks, "证据目录"), (details, "证据目录")]:
        missing = {tag for r in rows for tag in r[key].split()} - ids
        check(not missing, f"unresolved historical keys {sorted(missing)}")
    accepted_ids = {r["id"] for r in records if r["verdict"] == "pass" and r["evidence"].strip()}
    for table, state, column in [(features, "本轮状态", "正例证据"), (checks, "本轮结果", "证据目录"), (details, "本轮结果", "证据目录")]:
        for row in table:
            if row[state] == PASS:
                check(bool(row[column].split()) and set(row[column].split()) <= accepted_ids, "unverified prior pass "+row["编号"])
    expected = {(r["编号"], p) for r in features for p in ROUTES}
    check(len(features) == len(expected) == 540 and
          {(r["编号"], r["目标路由"]) for r in features} == expected, "expected 108 × 5 unique cells")
    for p in ROUTES:
        check(count([r for r in features if r["目标路由"] == p], "本轮状态") == old["scope"]["routes"][p],
              f"step19 state drift {p}")
    for rows, prefix in [(checks, "X"), (details, "A")]:
        check(len(rows) == 16 and {r["编号"] for r in rows} == {f"{prefix}{n:02}" for n in range(1,17)},
              f"bad {prefix} coverage")
        check(count(rows, "本轮结果") == old["scope"][prefix], f"{prefix} state drift")

    # A missing, failed or route-limited gate cannot grant credit to the other routes.
    gates = {}
    review_rows = []
    for name, label in LABELS.items():
        value = current.get(name)
        if value is None:
            ok, scope, text = None, (), "未提供独立结果"
        else:
            check(isinstance(value, dict) and type(value.get("passed")) is bool, f"invalid verdict {name}")
            ok = value["passed"]
            text = value.get("evidence", "")
            check(isinstance(text, str) and text.strip(), f"missing evidence description {name}")
            defaults = ("original",) if name in ("baseline_demo","standalone","history","profile") else HOST if name=="paired" else ALL
            scope = value.get("routes", list(defaults))
            check(isinstance(scope, list), f"invalid routes {name}")
            scope = tuple(ROUTES.get(str(p), str(p)) for p in scope)
            check(set(scope) <= set(ALL) and len(set(scope)) == len(scope), f"unknown or repeated route for {name}")
        gates[name] = ok, set(scope)
        review_rows.append({"键": name, "检查对象": label, "适用入口": " ".join(scope),
                            "本次判据": {None:"缺证", False:"未通过", True:"通过"}[ok], "证据与范围": text})

    def judge(names, routes, success, limit):
        missing, failed = [], []
        for key in names:
            ok, scope = gates[key]
            if ok is None or not set(routes) <= scope:
                missing.append(key)
            if ok is False and set(routes) & scope:
                failed.append(key)
        if failed:
            return DIFF, "本次未通过 " + "、".join(failed) + "。" + limit
        if missing:
            return PART, "本入口缺少完整证据 " + "、".join(missing) + "。" + limit
        return PASS, success

    # Scope, precision and source-equivalence gates are separate. The mixed
    # routes do not inherit the independent 96-case TwoPhasePGS result.
    assessment = load(source("step20/checked/assessment/assessment.json"))
    fixed = load(source("step20/fixed/summary.json"))
    engines = fixed["by_engine"]
    check(not fixed["run"]["smoke"] and not fixed["problems"] and not fixed["plain_observe_drift"],
          "invalid fixed-budget run")
    check(assessment["fixed"]["outside"] == {k: v["outside"] for k,v in engines.items()},
          "different exclusions in the two step20 records")
    for name in ["direct","ipc","batch","base_float","new_float","base_double","new_double"]:
        x = engines[name]
        check(x["cases"] == 96 and x["admissible"] == 96-len(set(x["outside"])), f"bad trial counts {name}")
    cost = load(source("step20/cost/summary.json"))
    ctrl = load(source("step20/clean/routes/summary.json"))
    sampled = read_csv(source("step20/checked/assessment/routes.csv"))
    protected = read_csv(source("step20/protected/paired.csv"))
    check(not cost["smoke"] and not ctrl["smoke"] and not ctrl["mismatches"] and not cost["errors"] and
          cost["grid"] == 300 and cost["validation_groups"] == 44 and ctrl["blocks"] == 10,
          "incomplete step20 comparison")
    check({r["target"] for r in protected} == {"loose","strict"}, "protected workload missing")
    starts = ["step20/frozen/" + n + ".log" for n in ["check","first-step-check","run1","run2"]]
    clean = all("failures=0" in source(k).read_text() for k in starts)
    fp = engines["new_float"]["admissible"]
    dp = engines["new_double"]["admissible"]
    validated = all(not engines[k]["outside"] for k in ("direct","ipc","batch"))
    mixed = {p: [r for r in sampled if r["group"] == "B" and r["route"] == p and
                  r["metric"] == "center_us"] for p in HOST}
    check(all({r["precision"] for r in items} == {"float","double"} and
              all(int(r["pairs"]) == 10 for r in items) for items in mixed.values()), "mixed samples missing")
    equal = refs("step20/cost/summary.json", "step20/checked/assessment/equal.csv",
                 "step20/protected/paired.csv", "step20/checked/assessment/routes.csv")
    fixed_refs = refs("step20/fixed/summary.json","step20/checked/assessment/assessment.json",
                      "step20/checked/assessment/matrix.csv")
    four = refs("step20/clean/routes/summary.json", "step20/checked/assessment/routes.csv")
    alloc = load(source("step20/checked/allocation/summary.json"))
    check(alloc["crosscheck_routes"] and not alloc["physical_mismatches"], "instrumented replay mismatch")
    slower = ctrl["decisions"]["D_all"].get("slower", 0)

    def bench(code, route):
        if code == "B02":
            if route == "original":
                return (PASS if clean and validated else DIFF), "原仓自检、无预热首步与独立进程种子对照。仅适用于原版。", refs(*starts) + " | " + fixed_refs
            return NA, "原仓命令仅针对独立基准。宿主种子与失效分别见 X07 至 X09。", refs(*starts)
        if code == "B03":
            if route == "original":
                msg = "独立进程逐条、批量分别通过 %d、%d 组，共 96 个配置。"%(
                    engines["ipc"]["admissible"], engines["batch"]["admissible"])
                return (PASS if validated else DIFF), msg, fixed_refs
            if route == "1":
                return (DIFF if min(fp,dp)<96 else PART), (
                    f"宿主纯双阶段 PGS 单精度 {fp}/96、双精度 {dp}/96。"
                    "超界配置不纳入等误差收益。没有在同一 96 组上另加 Bullet 原生约束。"), fixed_refs + " | " + four
            return PART, "四路独立受载试验有固定步长与预算。原版 96 组没有在本混合路线上全部回放。", four + " | " + fixed_refs
        if code == "B04":
            proof = refs("step20/confirm/paired.csv","step20/checked/allocation/summary.json")
            if route == "original":
                level, msg = judge(["profile"], ["original"],
                    "原仓 33 个单元开启 PHYSX_BRIDGE_PROFILE_PREP 与关闭对照，核验自检、32 组首步与 96 组完整物理签名及种子。仅限原仓直跑。",
                    "原仓分段剖析未获完整开关对照。")
                return (DIFF if level==DIFF else PART), msg+"独立 IPC 工作进程内部未做同样的分段剖析。", proof
            return PART, ("宿主构行与求解分开计时，分配插桩后核对状态。"
                          "未逐段剖析本路求解器。原仓剖析结果仅限原仓可执行程序。"), proof
        if route == "original":
            return (PASS if validated else DIFF), "独立进程和直跑对照，含通信。预算择优与 96 格固定预算分开。", equal + " | " + fixed_refs
        note = (f"同世界 {len(mixed[route])} 组各 10 对。单类链另做等误差扫描。"
                f"无外部关节时原始宿主与加载模块宿主 8 组中 {slower} 组确认较慢。")
        if route in ("3A","3B"):
            return PART, note+"三方混合没有独立的两档误差预算扫描。", equal
        return PASS, note+"判定限于受测预算和成本记录，不承诺速度领先。", equal

    outcomes = []
    for row in features:
        code, route = row["编号"], ROUTES[row["目标路由"]]
        prev = row["本轮状态"]
        verdict, reason = prev, row["偏差与理由"]
        keys, addref = [], ""
        if code in ("I01","I02","I03","I04","I05"):
            keys, success = {
                "I01": (["origins","clients"],"核对构行来源与实际调用。分别关闭供方的因果验证另列 X01。"),
                "I02": (["off","clients"],"仅覆盖所测关闭模块的原生程序、依赖与进程边界。"),
                "I03": (["precision","clients"],"转换和构行检查。原仓构行与独立工作进程均保持 FP32，双精度仅指宿主。"),
                "I04": (["abi","reload","clients"],"仅覆盖受测版本、加载拒绝、缓冲容量和卸载生命周期。"),
                "I05": (["capability","clients"],"核对受测能力标志和不支持组合的明确拒绝。"),
            }[code]
            if code=="I05" and route!="original":
                keys.append("paired")
            if code=="I02":
                addref = four
            verdict,reason=judge(keys,[route],success,reason)
        elif code=="B01" and route=="original":
            keys=["standalone","baseline_demo"]
            verdict,reason=judge(keys,[route],"按实际种子和末态判断各模式。",reason)
            reason+=" 原仓四个演示均记录 seeded_frames=0。独立 o:fp32 另测非零初值。"
        elif code in ("B02","B03","B04","B05"):
            verdict,reason,addref=bench(code,route)
            keys=(["profile"] if code=="B04" and route=="original" else ["performance"])
            if verdict==PASS:
                verdict,reason=judge(keys,[route],reason,reason)
        elif code in ("M01","M02","M03","M04") and prev==PASS:
            keys=["clients","capability"]
            verdict,reason=judge(keys,[route],reason,reason)
            addref=four
        elif code in ("S04","S05") and route=="1":
            addref=refs("step19/gate.json","step20/checked/assessment/assessment.json")
            keys=["numeric"]
        elif code=="H05" and route=="original":
            keys=["history"]
        check(verdict in {PASS,PART,DIFF,NA} and (prev!=DIFF or verdict==DIFF), code+" "+route)
        result=dict(row)
        if prev=="另阶段":
            result["适用性"]="不适用" if verdict==NA else ("原版独立" if route=="original" else "宿主")
            if verdict!=NA:
                result["实际后端及开关"]={"original":"独立 FP32 TwoPhasePGS","1":"宿主 PGS",
                    "2":"宿主 TGS","3A":"外部 PGS 与宿主 PGS/TGS 交错","3B":"外部 TGS 与宿主 PGS/TGS 交错"}[route]
        result.update(本轮状态=verdict,顺序19状态=prev,顺序19理由=row["偏差与理由"],复测记录=f19+"evidence.csv",
                      原证据索引=f19+"evidence.csv",增补证据=addref,顺序21检查键=" ".join(keys),
                      偏差与理由=reason,判据来源="本次复核" if keys or addref else "沿用顺序19，未扩大范围")
        result["顺序19拒绝或回退检查"]=result.pop("拒绝或回退检查")
        outcomes.append(result)

    for row in checks+details:
        code = row["编号"]
        row["顺序19结果"]=row["本轮结果"]
        row["顺序19边界"]=row["边界与差异"]
        row["原证据索引"]=f19+"evidence.csv"
        row["增补证据"]=""
        row["顺序21检查键"]=""
        if code in ("X01","X02"):
            keys = ["origins","paired"] if code=="X01" else ["clients","abi","reload"]
            msg = "策略 1 与内置对照分别禁用入口，核实来源和禁止回退。" if code=="X01" else "安装后对照活动句柄、容量和重载。"
            row["本轮结果"],row["边界与差异"]=judge(keys,HOST if code=="X01" else ALL,msg,row["顺序19边界"])
            row["顺序21检查键"]=" ".join(keys)
        elif code=="X16":
            row["本轮结果"]=DIFF if slower or dp<96 else PART
            row["增补证据"]=equal+" | "+fixed_refs
            row["顺序21检查键"]="performance"
            row["边界与差异"]=(f"固定预算双精度 {dp}/96，超界排除。旧应用对照 {slower}/8 较慢。"
                              "独立载荷批量的收益不外推到 TGS 或混合求解。")
        elif code=="X15":
            row["顺序21检查键"]="history"
        elif code in ("X07","X08","X09"):
            row["增补证据"]=four

    summary = {
        "coverage_rows":len(outcomes), "capabilities":len(expected)//5,
        "step19":count(features,"本轮状态"), "verdicts":count(outcomes,"本轮状态"),
        "routes":{p:count([row for row in outcomes if row["目标路由"]==p],"本轮状态") for p in ROUTES},
        "X":count(checks,"本轮结果"),"A":count(details,"本轮结果"),
        "failed_current":[k for k,(ok,_) in gates.items() if ok is False],
        "absent_current":[k for k,(ok,_) in gates.items() if ok is None],
        "step19_strict":old["passed"],"phase_outside":old["phase_outside"],
        "step20_outside":assessment["fixed"]["outside"],"pressure_outside":assessment["pressure_outside"],
        "step20_slower_D_all":slower,
        "profile":{"direct":gates["profile"][0],"worker":"未做进程内分段剖析","mixed":"未做完整分段剖析"},
        "current_sha256":hashlib.sha256(current_file.read_bytes()).hexdigest(),
        "input_sha256":dict(sorted(evidence.items())),
    }
    summary["strict_passed"]=bool(old["passed"] and not summary["failed_current"] and not summary["absent_current"]
        and not any(stats.get(k,0) for stats in [summary["verdicts"],summary["X"],summary["A"]] for k in (DIFF,PART)))
    out.mkdir(parents=True,exist_ok=False)
    for name, rows in [("acceptance",outcomes),("integration",checks),("additional",details),("current",review_rows)]:
        dump(out/(name+".csv"),rows)
    (out/"summary.json").write_text(json.dumps(summary,ensure_ascii=False,indent=2)+"\n",encoding="utf-8",newline="\n")
    print(json.dumps({k:summary[k] for k in ("coverage_rows","verdicts","X","A","strict_passed")},ensure_ascii=False))


if __name__ == "__main__":
    args=argparse.ArgumentParser(description=__doc__)
    for key in ("evidence","current","out"):
        args.add_argument(key,type=Path)
    ns=args.parse_args()
    review(ns.evidence,ns.current,ns.out)
