"""Render documented experiment summaries and independently reproduced core-model traces."""
import csv
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np

p = Path(__file__).resolve().parent
plt.rcParams.update({'font.family':'DejaVu Sans', 'font.size':11, 'axes.spines.top':False,
    'axes.spines.right':False, 'axes.edgecolor':'#AEBCC7','axes.labelcolor':'#354758',
    'xtick.color':'#354758','ytick.color':'#354758','text.color':'#172C40',
    'axes.titleweight':'bold','axes.titlesize':14,'figure.facecolor':'#F0F4F8','axes.facecolor':'white',
    'grid.color':'#DCE5EB', 'grid.alpha':.75, 'figure.dpi':160})
BLUE='#176EAA'; TEAL='#098479'; AMBER='#CD7D19'; RED='#BA3D44'; INK='#172C40'; GRAY='#718391'
def read(name): return list(csv.DictReader((p/name).open()))
summary = read('sitl_summary.csv')
def metric(scenario, condition, metric_name):
    matches = [r for r in summary if (r['scenario'], r['condition'], r['metric']) ==
               (scenario, condition, metric_name)]
    if len(matches) != 1:
        raise ValueError(f'Expected one summary row: {scenario}, {condition}, {metric_name}')
    return float(matches[0]['value'])
f=read('follower_convergence.csv'); q=read('planned_slot_separation.csv')
t=np.array([float(r['time_s']) for r in f]); e=np.array([float(r['slot_error_m']) for r in f])
st=np.array([float(r['time_s']) for r in q]); sep=np.array([float(r['min_pairwise_planned_separation_m']) for r in q])
def head(ax,title,sub):
    ax.set_title(title,loc='left',pad=26)
    ax.text(0,1.055,sub,transform=ax.transAxes,ha='left',va='bottom',fontsize=10,color=GRAY)
    ax.grid(axis='y',zorder=0)
    ax.set_axisbelow(True)
def delay(ax):
    head(ax,'Network delay vs tracking error','SITL · Reported per-condition maxima')
    vals = [metric('delay', f'{d:g} s delay', 'maximum_slot_error') for d in [.5,1,2]]
    ax.plot([.5,1,2],vals,marker='o',markersize=7,lw=2.8,color=BLUE)
    for x,y in zip([.5,1,2],vals):ax.annotate(f'{y:.1f} m',(x,y),xytext=(0,10),textcoords='offset points',ha='center',weight='bold')
    ax.set(xlabel='Injected message delay (s)',ylabel='Maximum slot error (m)',xticks=[.5,1,2],xlim=(.3,2.2),ylim=(0,4.7))
    lower = metric('delay','0.5/1/2 s tested together','minimum_separation')
    ax.text(.02,.025,f'Minimum separation ≥ {lower:g} m across tested delays',transform=ax.transAxes,color=GRAY,fontsize=9.5)
def clock(ax):
    head(ax,'GNSS time correction','SITL · One drone clock shifted by −1.5 s')
    x=np.arange(2); width=.32
    conditions = ['offset -1.5 s uncorrected', 'offset -1.5 s GNSS-corrected']
    for j,(key,name,col) in enumerate([('slot_error','Slot error',BLUE),('minimum_separation','Minimum separation',TEAL)]):
        vals = [metric('clock', c, key) for c in conditions]
        b=ax.bar(x+(j-.5)*width,vals,width,label=name,color=col,zorder=3)
        ax.bar_label(b,fmt='%.1f',padding=4,fontweight='bold',fontsize=11)
    ax.set(xticks=x,xticklabels=['Without correction','With correction'],ylabel='Distance (m)',ylim=(0,11.3))
    ax.legend(loc='upper center',ncol=2,frameon=False,fontsize=9.5)
def partition(ax,legend=True):
    head(ax,'2 | 2 network partition','SITL · Reported before/after quorum change')
    vals = [metric('partition_22', c, 'minimum_separation') for c in ['original implementation','quorum implementation']]
    b=ax.bar([0,1],vals,color=[RED,TEAL],width=.55,zorder=3)
    ax.bar_label(b,labels=[f'{x:g} m' for x in vals],padding=4,fontweight='bold')
    ax.axhline(4,color=AMBER,ls='--',lw=1.6,label='Configured 4 m separation')
    ax.set(xticks=[0,1],xticklabels=['Before quorum','After quorum'],ylabel='Minimum separation (m)',ylim=(0,11.5))
    ax.legend(loc='upper left',frameon=False,fontsize=9)
def safe(ax):
    head(ax,'Reported separation across fault scenarios','SITL · Gazebo minimum distances; ≥ = lower bound')
    labels=['Forced slot swap','3 | 1 split','Link cut + GPS fail','Leader lost','Delay tests','Battery fault','Manual flight','Loss tests']
    conditions = [('forced_swap','SITL reported runs'), ('partition_31','35 s partition'),
                  ('link_cut+gps_fail','reported combined run'), ('leader_lost','reported run'),
                  ('delay','0.5/1/2 s tested together'), ('battery','reported run'),
                  ('manual','reported run'), ('loss','30/60/90 percent tested together')]
    vals=[metric(a,b,'minimum_separation') for a,b in conditions]
    bounds={i for i,(a,b) in enumerate(conditions) if any(
        r['scenario']==a and r['condition']==b and r['metric']=='minimum_separation'
        and r['relation']=='>=' for r in summary)}
    y=np.arange(len(vals))
    ax.barh(y,vals,color=[GRAY if i in bounds else TEAL for i in y],height=.54)
    ax.axvline(4,color=AMBER,ls='--',lw=1.6)
    for i,v in enumerate(vals):ax.text(v+.12,i,('≥ ' if i in bounds else '')+f'{v:.1f}',va='center',fontsize=9,weight='bold')
    ax.set(yticks=y,yticklabels=labels,xlabel='Minimum separation (m)',xlim=(0,10.5))
    ax.invert_yaxis()
    ax.grid(axis='x',zorder=0);ax.grid(axis='y',visible=False)
def convergence(ax):
    head(ax,'Follower convergence','Core model · 4 m/s reference, τ = 0.5 s, Δt = 0.02 s')
    ax.plot(t,e,lw=2.6,color=BLUE)
    ax.axhline(1,color=TEAL,ls='--',label='1 m horizontal deadband')
    ax.axhline(2,color=GRAY,ls=':',label='2 m evaluation band')
    within_band = np.flatnonzero(np.maximum.accumulate(e[::-1])[::-1] <= 2.0)
    if len(within_band):
        j = within_band[0]
        ax.scatter([t[j]],[e[j]],s=45,color=BLUE,zorder=5)
        ax.annotate(f'≤ 2 m after {t[j]:.2f} s',xy=(t[j],e[j]),xytext=(12,7),arrowprops={'arrowstyle':'->','color':GRAY},fontsize=10,weight='bold')
    ax.text(59,1.5,f'≈ {e[-1]:.2g} m',ha='right',color=TEAL,weight='bold')
    ax.set(xlabel='Time (s)',ylabel='Euclidean slot error (m)',xlim=(0,60),ylim=(0,17))
    ax.legend(frameon=False,fontsize=9,loc='upper right')
def slots(ax):
    head(ax,'Planned slot-path clearance','Core geometry · Four slots; 12 s quintic transitions')
    stages=[]; prev=None
    for j,r in enumerate(q):
        if r['formation']!=prev or (prev is None):
            stages.append((st[j],r['formation']));prev=r['formation']
    # Last square is separated from first by two other phases.
    for i,(s,name) in enumerate(stages):
        end=stages[i+1][0] if i+1<len(stages) else st[-1]
        if i%2==0:ax.axvspan(s,end,color='#E7EEF3',alpha=.55)
        ax.text((s+end)/2,11.25,name.upper(),ha='center',va='center',fontsize=9,color=GRAY)
    ax.plot(st,sep,color=TEAL,lw=2.5)
    ax.axhline(4,ls='--',color=AMBER,lw=1.6,label='Configured separation (reference)')
    j=np.argmin(sep);ax.scatter(st[j],sep[j],color=TEAL,s=40,zorder=5)
    ax.annotate(f'Min {sep[j]:.2f} m',xy=(st[j],sep[j]),xytext=(st[j]+4,8.0),arrowprops={'arrowstyle':'->','color':GRAY},fontsize=10,weight='bold')
    ax.set(xlabel='Time (s)',ylabel='Minimum planned distance (m)',xlim=(0,st[-1]),ylim=(0,12.3))
    ax.legend(loc='lower right',frameon=False,fontsize=9)
funcs=[delay,clock,partition,safe,convergence,slots]
names=['01_network_delay','02_clock_sync','03_partition_quorum','04_sitl_separation','05_follower_convergence','06_planned_slot_clearance']
# Render each plot separately to keep evidence types distinct.
for fn,name in zip(funcs,names):
    fig,ax=plt.subplots(figsize=(8,5.2))
    fig.subplots_adjust(left=.16 if name!='04_sitl_separation' else .27,right=.95,top=.78,bottom=.18)
    fn(ax)
    fig.text(.08,.035,'Source: px4-virtual-leader-swarm · '+('reported SITL summary, single runs' if name[:2] in ['01','02','03','04'] else 'fresh C++ core-model/geometry run, not SITL flight'),fontsize=8.5,color=GRAY)
    fig.savefig(p/(name+'.png'),dpi=190)
    plt.close(fig)
