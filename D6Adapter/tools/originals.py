#!/usr/bin/env python3
"""Supplement the baseline archive/index/status guard with direct SHA-256 checks of source and build inputs."""
import sys
import json
import hashlib
import re
from pathlib import Path

root=Path(__file__).resolve().parents[1]
batch=sys.argv[1]
if not __debug__ or not re.fullmatch('step13-[A-Za-z0-9_-]+',batch):
    raise SystemExit(2)
before=root/'results/step01-20261215-122702-3tByYx/before'
out=root/'results'/batch/'originals'
out.mkdir()
def digest(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()
def select(p):
    n=p.name.lower()
    return (n in ('cmakelists.txt','cmakecache.txt','makefile','build.ninja','flags.make','link.txt',
                  'cmakepresets.json','cmakeuserpresets.json','meson.build','premake4.lua') or
            n.endswith(('.cmake','.cmake.in','.c','.cc','.cpp','.cxx','.cu','.cuh','.inl','.h','.hh',
                        '.hpp','.hxx','.inc','.ipp','.def','.s','.vcxproj','.props','.sln','.lua',
                        '.sh','.py','.ps1','.bat')) or
            (p.suffix=='.a' and str(p).startswith('build/native-complex-20261215/')))
summary={}
for repo in ['D6','bullet_p']:
    counts={}
    src=before/(repo+'.jsonl')
    with (out/(repo+'.sha256')).open('x') as manifest, src.open() as stream:
        for line in stream:
            name,kind,mode,size,sha,category=json.loads(line)
            if kind!='f' or not select(Path(name)):
                continue
            p=root.parent/repo/name
            assert p.is_file() and not p.is_symlink() and p.stat().st_size==size and digest(p)==sha, p
            counts[category]=counts.get(category,0)+1
            manifest.write(f"{sha}  {name}\n")
    assert sum(counts.values())>500
    summary[repo]=dict(manifest=digest(src),counts=counts,verified=sum(counts.values()),
                       head=json.loads((before/(repo+'.json')).read_text())['HEAD'])
(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(summary)
