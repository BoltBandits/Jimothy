"""Rebuild the historical comparison from tracked Jimothy telemetry."""
from pathlib import Path
import csv, re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

out=Path(__file__).resolve().parent
root=out.parent
base=root/'burst-speed-dec-30-31'
with (base/'bursts.csv').open() as fp:
    current=list(csv.DictReader(fp))
with (base/'selection.csv').open() as fp:
    selection=list(csv.DictReader(fp))
records=[]; traces=[]; old_audit=[]
def save(file,header,rows):
    with (out/file).open('w',newline='') as fp:
        w=csv.writer(fp,lineterminator='\n')
        w.writerow(header.split(','))
        w.writerows(rows)

def measure(t,v,g):
    t=t-t[0]
    z=v/g
    edges=np.r_[np.flatnonzero(z>=.95),len(t)]
    lows=[a+1+np.argmin(v[a+1:b]) for a,b in zip(edges,edges[1:])
          if b>a+1 and min(z[a+1:b])<=.92]
    return t,z,lows

def add(day,source,iteration,hold,t,z,lows,target):
    assert len(lows)==4 and np.any(z[lows[-1]+1:]>z[lows[-1]])
    records.append([day,source,iteration,hold,*[round(x,6) for x in t[lows]],
                    *[round(100*x,2) for x in z[lows]],round(np.mean(target)*60/28,1)])
    traces.append((source,iteration,hold,t,z,lows))

files=['red-blue-teleop-repeat-bursts.log','red-blue-teleop-third-pair.log',
       'jimothy-reduced-speed-burst.log','jimothy-new-wheel-bursts.log']
for f in files:
    rows=[]
    for line in (root/f).read_text().splitlines():
        if 'FLYWHEEL' not in line:continue
        d=dict(re.findall(r'(\w+)=([\w.-]+)',line))
        rows.append([float(d[k]) for k in ('time_s','actual','target','feed','windmill')])
    clock,v,g,rb,power=np.asarray(rows).T
    edges=np.diff(rb,prepend=0,append=0)
    for h,(a,b) in enumerate(zip(np.flatnonzero(edges>0),np.flatnonzero(edges<0)),1):
        t,z,lows=measure(clock[a:b+1],v[a:b+1],g[a:b+1])
        reason='included' if len(lows)==4 else 'dip count'
        if a==0 or b==len(rb):reason='incomplete RB window'
        if lows and not np.any(z[lows[-1]+1:]>z[lows[-1]]):reason='unconfirmed final low'
        old_audit.append([5,f,h,len(lows),reason,' '.join('%.4f'%x for x in t[lows])])
        if reason=='included':
            assert np.all(power[a:b]==-.25)
            add(5,f,'Windmill at -25%',h,t,z,lows,g[a:b])
for row in current:
    run=row['run']; hold=row['rb_hold']
    f,=root.glob(f'shooting-*/JimothyTeleOp-{run}-{hold}-velocity.csv')
    t,v,g,*_=np.loadtxt(f,delimiter=',',skiprows=1).T
    t,z,lows=measure(t,v,g)
    assert np.allclose(t[lows],[float(row[f'dip{i}_s']) for i in range(1,5)],atol=1e-6)
    add(int(row['dec_day']),run,row['iteration'],hold,t,z,lows,g)
assert len(records)==37
save('bursts.csv','dec_day,source,iteration,rb_hold,dip1_s,dip2_s,dip3_s,dip4_s,low1_pct,low2_pct,low3_pct,low4_pct,mean_target_rpm',records)
save('selection.csv','dec_day,source,rb_hold,dips,status,minima_s',old_audit+[list(r.values()) for r in selection])
groups={}
for row in records:
    groups.setdefault(row[2],[]).append(row[4:8])
latest=records[-1][2]
assert len(groups)==20 and latest=='7% boost 3'
stages=[('Windmill',groups['Windmill at -25%']),('Dec 30',[r[4:8] for r in records if r[0]==30]),
        ('Dec 31',[r[4:8] for r in records if r[0]==31]),('Latest 7%',groups[latest])]
print(old_audit)
for name,values in stages:print(name,np.mean(values,axis=0))
ink='#112f46'; muted='#496478'; orange='#b15314'; green='#00766d'; blue='#345c9c'
plt.rcParams.update({'font.family':'DejaVu Sans','text.color':ink,'xtick.color':muted,'svg.fonttype':'none','pdf.fonttype':42})
fig=plt.figure(figsize=(12.3,13.6),facecolor='white')
def title(x,y,label,size,color=ink):
    fig.text(x,y,label,fontsize=size,color=color,weight='bold')
title(.055,.962,'JIMOTHY     /     DECEMBER 2026                                        FOUR-DIP BURSTS',11,muted)
title(.055,.918,'Windmill vs. dual trigger wheels',27)
title(.055,.882,'The latest trigger-wheel bursts took 0.48 s longer on average.',16)
fig.text(.055,.851,'Time from the first RB sample to the fourth RPM minimum. Shorter is faster.',fontsize=13,color=muted)
for x,(label,values),col in zip([.055,.282,.51,.739],stages,[orange,blue,green,green]):
    title(x,.81,label.upper(),11,col)
    title(x,.772,'%.2f s'%np.mean(np.array(values)[:,3]),23,ink)
    fig.text(x,.747,f'{len(values)} bursts',fontsize=11,color=muted)
fig.text(.055,.712,'Dots show individual bursts. Diamonds show means. The latest three are included in the December 31 total.',fontsize=11,color=muted)
ax=fig.add_axes([.305,.115,.523,.553])
ax.set_xlim(1.27,6.14);ax.set_ylim(23.7,-.75);ax.xaxis.tick_top()
ax.tick_params(axis='x',length=0,pad=7,labelsize=11)
ax.set_xticks(range(2,7),[str(i)+' s' for i in range(2,7)])
ax.set_yticks([]);ax.spines[:].set_visible(False)
ax.grid(axis='x',color='#d8e3e7',lw=.8,zorder=-1)
tr=ax.get_yaxis_transform()
def txt(x,y,s,**kw):ax.text(x,y,s,transform=tr,va='center',clip_on=False,**kw)
for x,label in [(-.48,'ITERATION'),(1.115,'MEAN'),(1.22,'N')]:
    txt(x,-1.33,label,size=10,color=muted,ha='right' if x>0 else 'left',weight='bold')
for y,label,col,pale in [(0,'DEC 5     /     WINDMILL',orange,'#fff2e5'),(2.25,'DEC 30     /     TRIGGER WHEELS',blue,'#ebf1fc'),(10.5,'DEC 31     /     TRIGGER WHEELS',green,'#e5f5f2')]:
    ax.add_patch(plt.Rectangle((-.5,y-.49),1.75,.98,transform=tr,facecolor=pale,clip_on=False,zorder=2))
    txt(-.48,y,label,size=11,color=col,weight='bold')
for i,(lab,timing) in enumerate(groups.items()):
    times=np.array(timing)[:,3]
    y=i+1+1.25*(i>=1)+1.25*(i>=8)
    col=orange if i==0 else blue if i<8 else green
    txt(-.48,y,'7% boost 3  (latest)' if lab==latest else lab,size=11,weight='bold' if i in (0,19) else 'normal')
    ax.axhline(y+.5,lw=.55,color='#e2eaef',zorder=-1)
    ax.plot([min(times),max(times)],[y,y],lw=2,color=col,alpha=.4)
    ax.scatter(times,np.repeat(y-.145,len(times)),s=45,color=col,edgecolor='white',linewidth=.7,zorder=4)
    ax.scatter(np.mean(times),y+.14,s=47,marker='D',color=ink,edgecolor='white',linewidth=.6,zorder=5)
    txt(1.115,y,'%.2f s'%np.mean(times),ha='right',size=11,weight='bold')
    txt(1.22,y,str(len(times)),ha='right',size=11,color=muted)
title(.055,.079,'37 qualifying bursts   /   Four dips at or below 92% of target, with at least 95% recovery between dips.',11)
fig.text(.055,.051,'The windmill targeted 2,886 RPM and the latest run targeted 3,284 RPM. These trials used different settings.',size=11,color=muted)
fig.text(.055,.031,'The comparison measures flywheel loading. It cannot establish ball exits or scoring accuracy.',size=11,color=muted)
for ext in ('png','pdf','svg'):fig.savefig(out/f'fourth-dip.{ext}',dpi=160)
svg=out/'fourth-dip.svg'
svg.write_text('\n'.join(s.rstrip() for s in svg.read_text(encoding='utf8').splitlines())+'\n',encoding='utf8')
fig.savefig(out/'preview.png',dpi=76)
plt.close(fig)
with PdfPages(out/'traces.pdf') as pdf:
 for first in range(0,len(traces),8):
  fig,axes=plt.subplots(4,2,figsize=(11,10),layout='constrained')
  fig.suptitle('Jimothy   /   Four-dip burst audit     ·     Seconds from RB press     ·     RPM as % of target',size=14,weight='bold')
  for ax,item in zip(axes.flat,list(traces[first:first+8])+[None]*8):
   if not item:ax.axis('off');continue
   run,lab,press,t,z,lows=item
   ax.plot(t,z*100,color=ink,lw=1.2)
   ax.axhline(95,ls='--',color=muted,lw=.8);ax.axhline(92,ls=':',color=muted,lw=.8)
   ax.scatter(t[lows],z[lows]*100,color=orange,s=24,zorder=4)
   ax.axvline(t[lows[-1]],color=green,lw=1.2)
   ax.set_title(f'{lab}    /    RB {press}    /    {t[lows[-1]]:.3f} s',loc='left',size=11,weight='bold')
   ax.set_xlim(0,t[-1]);ax.set_ylim(min(80,min(z)*100-9),105)
   ax.text(.985,.05,run.replace('red-blue-teleop-',''),ha='right',transform=ax.transAxes,color=muted,fontsize=9)
   ax.spines[['top','right']].set_visible(False)
  pdf.savefig(fig);plt.close(fig)
