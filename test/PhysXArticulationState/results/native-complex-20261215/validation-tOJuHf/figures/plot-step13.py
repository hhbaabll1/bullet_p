"""Recalculate the three outliers directly from the original trajectory CSVs in the evidence archive."""
from pathlib import Path
import os, zipfile, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.lines import Line2D

folder=Path(__file__).resolve().parent
out=folder.parent
fontfile=Path(os.environ.get('STEP13_FONT','C:/Windows/Fonts/msyh.ttc'))
if fontfile.exists():
    fm.fontManager.addfont(str(fontfile))
    font=fm.FontProperties(fname=str(fontfile)).get_name()
else:
    font='Noto Sans CJK SC'
import math,csv,io
archive=zipfile.ZipFile(out/'native-complex-evidence.zip')
base='results/validation-tOJuHf/'
def samples(m,scene):
 t=list(csv.DictReader(io.StringIO(archive.read(base+m+'/complex/'+scene+'.csv').decode())))
 return {r:[{k:float(v) for k,v in line.items() if v and k not in ['route','scene']} for line in t if line['route']==r] for r in ['full','sdk','mixed']}
def chord(x,y):
 return max(min(math.sqrt(sum((x[a+c]-j*y[a+c])**2 for c in 'xyzw')) for j in (-1,1)) for a in ('ra_','rb_'))


ink='#162E43'
sub='#425A70'
blue='#1466A5'
green='#008077'
rust='#AF511B'
grey='#E1E7EC'
plt.rcParams.update({'font.family':font,'font.size':11,'text.color':ink,'axes.labelcolor':sub,
                     'xtick.color':sub,'ytick.color':sub,'axes.spines.top':False,'axes.spines.left':False,
                     'axes.spines.right':False,'axes.edgecolor':grey,'axes.linewidth':1,'axes.unicode_minus':False})
fig=plt.figure(figsize=(12,8.55),dpi=160)
def plotbox(pos):
    ax=fig.add_axes(pos)
    ax.set_axisbelow(True)
    ax.yaxis.grid(True,color=grey,linewidth=.8)
    ax.tick_params(axis='both',length=0,pad=7,labelsize=10)
    return ax
def label(x,y,s,size=12,color=ink,bold=False,align='left'):
    fig.text(x,y,s,fontsize=size,color=color,va='center',ha=align,fontweight='bold' if bold else 'normal')
label(.055,.955,'全 TGS 与原版 PhysX 的三组超限轨迹',21,bold=True)
label(.945,.953,'bullet_p   /   CPU TGS   /   2026-12-15',10,sub,align='right')
label(.055,.89,'扭转摩擦     姿态误差随时间逐步累积',14,bold=True)
label(.055,.852,'四元数弦长误差（× 0.0001）',10,sub)
ax=plotbox([.096,.568,.79,.251])
ax.set_xlim(0,511)
ax.set_ylim(0,1.68)
ax.set_yticks([0,.5,1,1.5])
ax.set_xticks([0,64,128,192,256,320,384,448,511])
ax.axhline(y=1,color=rust,ls=(0,(3,3)),lw=1.4)
ax.text(518,1,'门槛 1.0',color=rust,va='center',fontsize=10,clip_on=False)
for m,c,ls,lab,delta in [('double',blue,'-','双精度',.02),('float',green,(0,(5,2)),'单精度',-.035)]:
    t=samples(m,'cx_twist')
    y=[chord(a,b)*1e4 for a,b in zip(t['full'],t['sdk'])]
    first=next(i for i,v in enumerate(y) if v>=1)
    assert len(y)==512 and first==dict(double=281,float=304)[m]
    ax.plot(range(len(y)),y,linewidth=2.1,color=c,linestyle=ls)
    ax.text(518,y[-1]+delta,lab,color=c,va='center',fontsize=11,clip_on=False)
    ax.scatter([first],[y[first]],color=c,s=26,zorder=4)
    offset=(-38,29) if m=='double' else (42,-30)
    ax.annotate(f'帧 {first}',(first,y[first]),xytext=offset,ha='center',va='center',textcoords='offset points',
                color=c,fontsize=10,arrowprops=dict(arrowstyle='-',color=c,lw=1))
label(.947,.538,'帧号',10,sub,align='right')
label(.055,.462,'多 link CCD     关节坐标的最大差异出现在命中帧',14,bold=True)
label(.055,.422,'第二个滑块的关节坐标 q2，双精度，取前 7 帧',10,sub)
handles=[Line2D([0],[0],color=blue,lw=2,label='全 TGS',marker='o',markersize=4.2),
         Line2D([0],[0],color=rust,ls='--',lw=1.8,label='原版关节缓存',marker='s',markerfacecolor='none',markersize=6)]
fig.legend(handles=handles,loc='center right',bbox_to_anchor=(.947,.42),frameon=False,ncol=2,fontsize=10)
for k,(case,name) in enumerate([('cx_ccd_links','同一时刻命中'),('cx_ccd_stagger','同帧错时命中')]):
    x=.096+.466*k
    label(x,.374,name,11,bold=True)
    ax=plotbox([x,.148,.36,.197])
    ax.set_xlim(-.12,6.13)
    ax.set_ylim(.702,1.685)
    ax.set_yticks([.75,1,1.25,1.5])
    ax.set_xticks(range(7))
    t=samples('double',case)
    ax.axvspan(.84,1.16,color=rust,lw=0,alpha=.07)
    for route,c,style,marker in [('sdk',rust,'--','s'),('full',blue,'-','o')]:
        v=[r['q2'] for r in t[route][:7]]
        ax.plot(range(7),v,color=c,linestyle=style,lw=1.9,marker=marker,markersize=7 if route=='sdk' else 4.2,
                markerfacecolor='none' if route=='sdk' else c)
        ax.text(1.26,v[1]+(.032 if route=='sdk' else -.082),f'{v[1]:.4f}',fontsize=10,va='center',ha='left',color=c)
label(.947,.101,'帧号',10,sub,align='right')
label(.055,.044,'帧 1 两侧滑块均已停在 x ≈ −0.25。此时原版公开关节缓存仍给出速度 100，全 TGS 已写回 0。',10.5,sub)
fig.savefig(folder/'trajectory-errors.png',dpi=167)
fig.savefig(folder/'trajectory-errors.pdf',dpi=167)
plt.close(fig)
