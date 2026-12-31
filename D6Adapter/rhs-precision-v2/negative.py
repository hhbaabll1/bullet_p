#!/usr/bin/env python3
"""Negative controls. Substitute one ULP in memory only, after reading a captured value."""
from pathlib import Path
import csv,math,sys,contextlib,io
from unittest.mock import patch
from rational import compare
if not __debug__:raise SystemExit("run without -O")
root=Path(sys.argv[1]).resolve()
data=root/'accepted/suite'
reader=csv.reader
for mode,which,column,frame in [('rhs32','position',3,'2'),('rhs32','velocity',4,'2'),
                                 ('mixed64','position',3,'2'),('host64','velocity',4,'1')]:
    path=data/mode/'double.phase.csv'
    edits=[]
    def mutate(f,*args,**kwargs):
        for line in reader(f,*args,**kwargs):
            if Path(f.name)==path and line[:3]==['lock_x_pair',frame,'0']:
                x=float(line[column])
                line[column]=repr(math.nextafter(x,math.inf))
                edits.append((x,line[column]))
            yield line
    def select(f,*args,**kwargs):
        if Path(f.name)==path:return mutate(f,*args,**kwargs)
        return reader(f,*args,**kwargs)
    diagnostic=io.StringIO()
    with patch.object(csv,'reader',select), contextlib.redirect_stdout(diagnostic):
        try:compare(root)
        except SystemExit as e:
            assert str(e)=='rational model mismatch'
        else:raise AssertionError('failed to detect injected difference')
    text=diagnostic.getvalue().strip()
    assert len(edits)==1 and text.count('first difference')==1 and repr(mode) in text
    assert "'rhs'" in text and repr(((int(frame),0),column-3)) in text
    print(mode,which,'DETECTED',*edits[0])
print('Mutation controls passed')
