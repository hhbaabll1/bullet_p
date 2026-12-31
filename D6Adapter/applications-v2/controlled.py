import sys,csv
from pathlib import Path
p=Path(sys.argv[1])
rows=list(csv.DictReader((p/'home.csv').open()))
for pose in ['prone','supine','home']:
    with (p/('controlled-'+pose+'.csv')).open('w',newline='') as f:
        def send(*vals):print(','.join(map(str,vals)),file=f)
        for tick in range(10):
            if tick==2:send('push','0.02','-0.01')
            mode='WALK' if pose=='home' or tick>=8 else 'RECOVERY'
            send('target',mode,0,0,0,*[r['angle_rad'] for r in rows])
        send('quit')
