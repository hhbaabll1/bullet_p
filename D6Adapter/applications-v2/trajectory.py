"""Use exact bytes except elapsed microseconds. Check phase rows, residuals and every other field."""
import csv,hashlib,json,sys
from pathlib import Path
def digest(p):
    if not p.name.endswith('-phases.csv'):return hashlib.sha256(p.read_bytes()).hexdigest()
    with p.open(newline='') as fp:
        tab=csv.reader(fp)
        header=next(tab)
        use=[i for i,k in enumerate(header) if k not in ('pgs_us','correction_us')]
        data=[header]
        for row in tab:
            assert len(row)==len(header)
            data.append([row[i] for i in use])
    return hashlib.sha256(json.dumps(data,separators=(',',':')).encode()).hexdigest()
if __name__=='__main__':
    checks=(Path(__file__).parent/'expected.txt').read_text().splitlines()
    for row in checks:
        h,n=row.split('  ',1)
        if digest(Path(sys.argv[1])/n)!=h:raise SystemExit('Mismatch '+n)
    print('MATCH',len(checks),'CSV files, excluding only pgs_us and correction_us')
