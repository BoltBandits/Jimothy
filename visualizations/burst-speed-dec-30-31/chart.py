from pathlib import Path
import numpy as np, csv, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
from matplotlib.backends.backend_pdf import PdfPages
out=Path(__file__).resolve().parent
labels=dict(zip("6881016 7886664 8369411 8749915 9735046 9935048 0141937 5487433 6763789 7249267 7541033 7917271 8361196 8688728 9166754 0973636 2604280 2691039 2917484".split(),
["Steady feeder","Synced feed","80% trigger","2,985 RPM","Pulses 1","Pulses 2","Pulses 3","Pulses at 2,985 RPM","Reverse, P = 45","Reverse, P = 50","P = 50 repeat","20% reverse","90% forward","90% repeat","150 ms reverse","5% boost","7% boost 1","7% boost 2","7% boost 3"]))
runs={}; audit=[]; traces=[]; records=[]
ignored={('1798758361196',6),('1798758688728',2),('1798762604280',7)}
for f in sorted(out.parent.glob('shooting-*/JimothyTeleOp-*-velocity.csv'),key=lambda f:f.name):
 _,run,press,_=f.stem.split('-')
 if not 1798617600000<=int(run)<1798790400000:continue
 day=30 if int(run)<1798704000000 else 31
 t,v,g,r,*_=np.loadtxt(f,delimiter=',',skiprows=1,ndmin=2).T
 assert r[0] and np.all(r[:-1]) and not r[-1] and np.all(np.diff(t)>0)
 t-=t[0];z=v/g
 edges=np.r_[np.flatnonzero(z>=.95),len(t)]
 lows=[]
 for a,b in zip(edges,edges[1:]):
  if b>a+1 and min(z[a+1:b])<=.92:
   lows.append(a+1+np.argmin(v[a+1:b]))
 reason='included' if len(lows)==4 else 'dip count'
 if (run,int(press)) in ignored:reason='previously excluded'
 if lows and not np.any(v[lows[-1]+1:]>v[lows[-1]]):reason='unconfirmed final low'
 audit.append([day,run,press,len(lows),reason,' '.join('%.4f'%x for x in t[lows])])
 if reason!='included':continue
 lab=labels[run[-7:]]
 runs.setdefault(run,[]).append(t[lows[3]])
 traces.append((run,lab,press,t,z,lows))
 records.append([day,run,lab,press,*['%.6f'%x for x in t[lows]],*['%.2f'%x for x in 100*z[lows]]])
def save(name,header,body):
 with (out/name).open('w',newline='') as fp:
  w=csv.writer(fp);w.writerow(header.split(','));w.writerows(body)
save('selection.csv','dec_day,run,rb_hold,dips,status,minima_s',audit)
save('bursts.csv','dec_day,run,iteration,rb_hold,dip1_s,dip2_s,dip3_s,dip4_s,low1_pct,low2_pct,low3_pct,low4_pct',records)
days=[np.array([t[lows[-1]] for run,lab,press,t,z,lows in traces if (int(run)<1798704000000)==before]) for before in (True,False)]
print(len(audit),len(records),len(runs),[(len(a),np.mean(a),np.median(a)) for a in days])
print(list(runs),[round(np.mean(a),4) for a in runs.values()])
print('strict',[(len(x),np.median(x)) for x in [[float(row[7]) for row in records if row[0]==d and max(map(float,row[8:]))<=90] for d in (30,31)]])

ink='#102e44'; gray='#496578'; cols=['#a95417','#00766d']; pale=['#fff4e6','#e7f6f3']
plt.rcParams.update({'font.family':'DejaVu Sans','text.color':ink,'axes.labelcolor':ink,'svg.fonttype':'none','pdf.fonttype':42})
fig=plt.figure(figsize=(12,11.5),facecolor='white')
fig.text(.055,.955,'JIMOTHY    /    SHOOTER TESTS                                         DECEMBER 30–31, 2026',color=gray,size=11,weight='bold')
fig.text(.055,.907,'Time from RB press to the fourth RPM dip',size=25,weight='bold')
fig.text(.055,.868,'Average time fell 37% across the two days',size=17,weight='bold',color=cols[1])
fig.text(.055,.837,'Each dot is one burst. Diamonds show the run average. Shorter times are better.',size=12,color=gray)
ax=fig.add_axes([.32,.108,.515,.70])
ax.set_xlim(1.45,6.15);ax.set_ylim(21.55,-.85)
ax.xaxis.tick_top();ax.tick_params(axis='x',labelsize=11,colors=gray,length=0,pad=8)
ax.set_xticks(range(2,7),[str(i)+' s' for i in range(2,7)])
ax.set_yticks([]);ax.spines[:].set_visible(False)
ax.grid(axis='x',color='#d8e3e7',lw=.8,zorder=-1)
tr=ax.get_yaxis_transform()
def txt(x,y,s,**kw):ax.text(x,y,s,transform=tr,va='center',clip_on=False,**kw)
for x,s in [(-.51,'TEST ORDER'),(1.10,'MEAN'),(1.22,'N')]:
 txt(x,-1.42,s,size=10,color=gray,ha='right' if x>0 else 'left',weight='bold')
for j,y in enumerate([0,8.5]):
 ax.add_patch(plt.Rectangle((-.535,y-.48),1.79,.96,transform=tr,facecolor=pale[j],clip_on=False,zorder=2))
 txt(-.51,y,'DEC '+str(30+j),size=11,color=cols[j],weight='bold')
 txt(1.1,y,'%.2f s'%np.mean(days[j]),ha='right',color=cols[j],weight='bold',size=12)
 txt(1.22,y,str(len(days[j])),ha='right',color=cols[j],weight='bold',size=11)
for i,(run,times) in enumerate(runs.items()):
 j=int(i>=7);y=i+1+j*1.5; c=cols[j]
 txt(-.51,y,'%02d'%(i+1),size=10,color=gray)
 txt(-.433,y,labels[run[-7:]],size=11)
 ax.axhline(y+.5,lw=.55,color='#e2eaef',zorder=-1)
 ax.plot([min(times),max(times)],[y,y],lw=2,color=c,alpha=.38)
 ax.scatter(times,np.repeat(y-.14,len(times)),s=41,facecolor=c,edgecolor='white',linewidth=.65,zorder=4)
 ax.scatter(np.mean(times),y+.125,s=47,marker='D',color=ink,edgecolor='white',linewidth=.6,zorder=5)
 txt(1.1,y,'%.2f s'%np.mean(times),ha='right',size=11,weight='bold')
 txt(1.22,y,str(len(times)),ha='right',size=11,color=gray)
fig.text(.055,.065,'34 bursts with exactly four dips   /   N = qualifying bursts   /   Daily means give each burst equal weight.',size=11,weight='bold')
fig.text(.055,.038,'Each dip reached ≤92% of target with ≥95% between dips. Timing ends at the fourth minimum. RPM does not confirm ball exits.',size=10,color=gray)
for ext in ['png','svg','pdf']:fig.savefig(out/('fourth-dip.'+ext),dpi=180)
fig.savefig(out/'preview.png',dpi=87)
plt.close(fig)
with PdfPages(out/'traces.pdf') as pdf:
 for first in range(0,len(traces),8):
  fig,axes=plt.subplots(4,2,figsize=(11,10),layout='constrained')
  fig.suptitle('Jimothy   /   Four-dip burst audit     ·     Seconds from RB press     ·     RPM as % of target',size=14,weight='bold')
  for ax,item in zip(axes.flat,list(traces[first:first+8])+[None]*8):
   if not item:ax.axis('off');continue
   run,lab,press,t,z,lows=item
   ax.plot(t,z*100,color=ink,lw=1.2)
   ax.axhline(95,ls='--',color=gray,lw=.8);ax.axhline(92,ls=':',color=gray,lw=.8)
   ax.scatter(t[lows],z[lows]*100,color=cols[0],s=24,zorder=4)
   ax.axvline(t[lows[-1]],color=cols[1],lw=1.2)
   ax.set_title(f'{lab}    /    RB {press}    /    {t[lows[-1]]:.3f} s',loc='left',size=11,weight='bold')
   ax.set_xlim(0,t[-1]);ax.set_ylim(min(80,min(z)*100-4),105)
   ax.text(.985,.05,run,ha='right',transform=ax.transAxes,color=gray,fontsize=9)
   ax.spines[['top','right']].set_visible(False)
  pdf.savefig(fig);plt.close(fig)
