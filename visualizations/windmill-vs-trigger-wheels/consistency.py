"""Chart all preset tests separately from the six matched-size raw traces."""
from pathlib import Path
import csv,json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
out=Path(__file__).resolve().parent
def table(name,cols,data):
    with (out/name).open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(cols.split(','))
        w.writerows(data)
with (out/'bursts.csv').open() as fp:
    rows=list(csv.DictReader(fp))
groups=[rows[:3],rows[-3:]]
assert all(r['dec_day']=='5' for r in groups[0])
assert all(r['source']=='1798762917484' for r in groups[1])
# Approximate readings of markers in windmill-average-burst-timing.png.
# Use first-trial labels from windmill-last-dip-and-feed-off.png.
presets=json.loads((out.parent/'windmill-tuning'/'tuning-data.json').read_text())['presets']
# Each tuple gives low, mean, high. When a marker is obscured, use the
# mean diamond directly. Do not infer individual trials from a group mean.
onset=[(1.94,2.03,2.13),(2.45,2.55,2.66),(1.65,2.09,3.28),(.96,1.55,2.15),(.40,1.,1.58),
       (1.97,2.12,2.33),(.27,2.72,5.58),(1.77,2.85,3.92),(1.71,2.43,3.),(2.05,2.5,3.36)]
off=[(2.71,2.74,2.77),(3.11,3.12,3.14),(2.12,2.68,3.95),(1.96,2.35,2.62),(2.05,2.17,2.29),
     (2.38,2.75,3.07),(1.66,3.65,6.45),(2.72,3.78,4.85),(2.59,3.21,3.84),(2.71,3.26,4.22)]
assert sum(p['trials'] for p in presets)==28
summary=[[p['power'],p['trials'],*[round(x,1) for x in a+b]] for p,a,b in zip(presets,onset,off)]
table('preset-estimates.csv','power,n,onset_min_s,onset_mean_s,onset_max_s,off_min_s,off_mean_s,off_max_s',summary)
ink='#142e44'; muted='#486478'; orange='#ae4c12'; teal='#007669'
plt.rcParams.update({'font.family':'DejaVu Sans','text.color':ink,'xtick.color':muted,'ytick.color':muted,'pdf.fonttype':42})
fig=plt.figure(figsize=(12,11.5))
def title(x,y,s,size,c=ink):
    fig.text(x,y,s,fontsize=size,weight='bold',color=c)
title(.055,.951,'JIMOTHY     /     DECEMBER 2026                                      FEED CONSISTENCY',11,muted)
title(.055,.902,'The windmill fed faster, with less even spacing',23)
fig.text(.055,.865,'Three qualifying windmill bursts vs. the latest three dual-trigger bursts. Each dot marks an RPM minimum.',fontsize=12)
ax=fig.add_axes([.21,.61,.53,.209])
ax.set(xlim=(0,2.75),ylim=(-.55,6.55))
ax.set_xticks(np.arange(0,2.6,.5),['0','0.5 s','1.0 s','1.5 s','2.0 s','2.5 s'])
ax.set_yticks([]);ax.grid(axis='x',color='#d7e2e9',lw=.8);ax.spines[:].set_visible(False)
data=[]
for j,(grp,name,col) in enumerate(zip(groups,['Windmill','Trigger wheels'],[orange,teal])):
    times=np.array([[float(row[f'dip{i}_s']) for i in range(1,5)] for row in grp])
    gaps=np.diff(times,axis=1)*1000
    for k,t in enumerate(times):
        y=6-j*4-k
        ax.text(-.03,y,f'{name}  {k+1}',ha='right',va='center',transform=ax.get_yaxis_transform(),weight='bold',color=col,size=11)
        ax.plot([0,t[-1]],[y,y],lw=2,color=col,alpha=.35)
        ax.scatter(t,[y]*4,s=70,color=col,zorder=4,edgecolors='white')
        ax.text(t[-1]+.05,y,f'{t[-1]:.2f}',va='center',size=10)
        data.append([name,k+1,grp[k]['source'],grp[k]['rb_hold'],*[round(x,2) for x in gaps[k]],round(t[-1],4)])
    y=.784-j*.122
    title(.775,y,f'{np.mean(gaps):.0f} ms mean gap',13,col)
    fig.text(.775,y-.024,f'{np.min(gaps):.0f}–{np.max(gaps):.0f} ms range',size=11)
    fig.text(.775,y-.047,f'{np.std(gaps):.0f} ms std. deviation',size=11)
table('spacing.csv','mechanism,burst,source,rb_hold,gap12_ms,gap23_ms,gap34_ms,fourth_low_s',data)
title(.055,.533,'Windmill preset study   /   28 sustained feeds',18)
fig.text(.055,.499,'Separate measurements from the original charts. Lines show the approximate range at each power and dots show means.',size=11)
for j,(values,label,col) in enumerate(zip([onset,off],['Last visible dip began','Driver stopped feeding'],[orange,ink])):
    ax=fig.add_axes([.176+j*.411,.135,.36,.30])
    ax.set_xlim(0,6.7);ax.set_ylim(9.55,-.55)
    ax.set_xticks([0,1,2,3,4,5,6]);ax.set_xlabel('Seconds from feed start',color=muted)
    ax.set_title(label,loc='left',color=col,weight='bold',fontsize=13,pad=11)
    ax.set_yticks(range(10),[f"{abs(p['power'])*100:g}%    n={p['trials']}" for p in presets] if j==0 else ['']*10)
    ax.tick_params(axis='y',length=0,pad=10);ax.spines[:].set_visible(False);ax.grid(axis='x',color='#d7e2e9',lw=.8)
    for i,a in enumerate(values):
        ax.plot([min(a),max(a)],[i,i],color=col,lw=3,alpha=.55,solid_capstyle='round')
        ax.scatter(a[1],i,color=col,edgecolors='white',s=66,zorder=4)
    ax.axhspan(3.5,4.5,color='#fff3db',zorder=-2)
title(.055,.060,'The team described the uneven feeding as the “windmill popcorn effect.”',12)
fig.text(.055,.032,'Overlapping loads can hide dips. Neither timing marker in the preset study identifies the fourth RPM minimum.',size=11,color=muted)
for ext in ('png','pdf'):fig.savefig(out/f'consistency.{ext}',dpi=160)
fig.savefig(out/'consistency-preview.png',dpi=76)
