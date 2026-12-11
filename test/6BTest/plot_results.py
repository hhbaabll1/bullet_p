#!/usr/bin/env python3
"""Plot measured trajectories and the two C++ source reconstructions."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
for experiment in ('Single','Double','Cube'):
    current=root/'results'/f'{experiment}_velocity'
    aligned=np.genfromtxt(current/'aligned_reference.csv',delimiter=',',names=True)
    trials=np.unique(aligned['real_repeat'])
    first=aligned[aligned['real_repeat']==trials[0]]
    legacy=np.genfromtxt(root/'results'/f'{experiment}_legacy'/'trajectory.csv',delimiter=',',names=True)
    fig,axes=plt.subplots(2,3,figsize=(13,7),sharex=True,layout='constrained')
    for row,body in enumerate(('wrist','cube')):
        for col,axis in enumerate('xyz'):
            ax=axes[row,col];field=f'{body}_{axis}'
            real=np.stack([aligned[f'real_{field}'][aligned['real_repeat']==i] for i in trials])
            mean=real.mean(axis=0);std=real.std(axis=0)
            t=first['time_s']
            ax.fill_between(t,mean-std,mean+std,color='black',alpha=.13,label='Real +/- 1 std')
            ax.plot(t,mean,color='black',label='Real mean (20 trials)')
            ax.plot(t,first[f'archived_{field}'],color='#1769aa',label='Archived PyBullet')
            ax.plot(t,first[f'native_{field}'],color='#e56b24',linestyle='--',label='C++ current source')
            ax.plot(legacy['time_s'],legacy[field],color='#53a653',linestyle=':',label='C++ historical source')
            ax.set_title(f'{body.capitalize()} {axis}');ax.set_ylabel('Position [m]');ax.grid(alpha=.2)
            if row==1:ax.set_xlabel('Time [s] (archive time inferred)')
    axes[0,0].legend(fontsize=8)
    fig.suptitle(f'{experiment}: unshifted trajectories; no parameter fitting')
    fig.savefig(root/'results'/f'{experiment}_comparison.png',dpi=160)
    fig.savefig(root/'results'/f'{experiment}_comparison.pdf')
    plt.close(fig)
print('Wrote three PNG/PDF trajectory comparisons.')
