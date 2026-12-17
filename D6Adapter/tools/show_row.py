#!/usr/bin/env python3
"""Read two row dumps without requiring either physics engine."""
import argparse
import csv
import struct
from pathlib import Path

def find(path,name,ordinal=None):
    with path.open(newline="",encoding="ascii") as f:
        for row in csv.DictReader(f,delimiter="\t"):
            if row["name"]==name and (ordinal is None or int(row["ordinal"])==ordinal):
                return row
    raise SystemExit(f"Missing case {name}, ordinal {ordinal} in {path}")

def display(field,value):
    if field in {"kind","axis","flags","solveHint"}:
        return value
    x=struct.unpack(">f",bytes.fromhex(value))[0]
    return f"{x:.9g} [0x{value}]"

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path,help="Directory containing the three TSV files")
    p.add_argument("case",help="Name in cases.tsv")
    p.add_argument("ordinal",type=int,nargs="?",default=0,help="Zero-based original row index")
    args=p.parse_args()
    case=find(args.folder/"cases.tsv",args.case)
    print(" ".join(f"{k}={v}" for k,v in case.items()))
    if not int(case["count"]):
        print("No rows emitted" if int(case["accepted"]) else "Input rejected")
        return
    if not 0<=args.ordinal<int(case["count"]):
        p.error("ordinal outside this batch")
    a,b=[find(args.folder/file,args.case,args.ordinal) for file in ("original.tsv","external.tsv")]
    if list(a)!=list(b) or len(a)!=24:
        raise SystemExit("incompatible dump columns")
    print(f"ordinal={args.ordinal}")
    print(f"{'field':18} {'original':32} {'external':32} result")
    differences=0
    for k in list(a)[2:]:
        different=a[k]!=b[k]
        differences+=different
        print(f"{k:18} {display(k,a[k]):32} {display(k,b[k]):32} {'DIFF' if different else 'OK'}")
    if differences:
        raise SystemExit(f"{differences} differences")

if __name__=="__main__":
    main()
