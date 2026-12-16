"""Quick comparison of paired simulated field kits. Expects scored trials in the local bench."""
import csv
import json
from pathlib import Path
import re
import sys
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D
root=Path(sys.argv[1])
dest=Path(sys.argv[2])
dest.mkdir(exist_ok=True,parents=True)
os.environ['LARGE_ROOM']='1'
from world import SCENES

font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=str(font)).get_name(),
                     'axes.unicode_minus':False,'text.color':'#162e39'})
palette=('#00766c','#c95920')
cases=[
    ('rows','三排交错建筑',[-.8,10.4,-3.3,3.0]),
    ('screen','长墙挡路',[-.9,6.3,-1.1,3.3]),
    ('visited_exit/leg-1','第一段   驶入凹区',[-1.15,4,-1.57,1.57]),
    ('visited_exit/leg-2','第二段   回到出口，绕向墙外',[-.55,6.68,-2.85,2.56])]
fig,panels=plt.subplots(2,2,figsize=(12,9.95))
fig.subplots_adjust(left=.052,right=.983,top=.800,bottom=.082,hspace=.435,wspace=.095)
fig.text(.054,.942,'同一组障碍，两个版本怎么走',fontsize=20,weight='bold')
fig.text(.054,.912,'假底盘闭环    /    横纵坐标为米    /    每个版本各跑一次    /    仅扫描模拟器有场景几何',fontsize=10.5,color='#45596c')
fig.legend(handles=[Line2D([],[],color=c,label=l,linewidth=3,ls='-' if c==palette[0] else '--') for c,l in zip(palette,['A  连续跟踪','B  分段观察'])]+[
    Line2D([],[],color=palette[1],marker='o',ls='None',mfc='none',ms=8,label='B  观察点'),
    Line2D([],[],marker='o',c='#22364e',ls='None',label='起点'),
    Line2D([],[],marker='x',c='#9c225b',ls='None',label='目标')],ncol=3,loc='upper right',bbox_to_anchor=(.99,.988),frameon=False)
rows=[]
for ax,(suffix,title,limits) in zip(panels.ravel(),cases):
    base=suffix.split('/')[0]
    scene=SCENES[base]
    for x,y,x2,y2 in scene[1]:
        ax.add_patch(Rectangle((x,y),x2-x,y2-y,color='#526779',zorder=2))
    ax.set_facecolor('#f4f6f8')
    ax.set_axisbelow(True)
    ax.set_xlim(limits[:2]); ax.set_ylim(limits[2:])
    ax.set_aspect('equal')
    ax.grid(c='#d9dfe4',lw=.7)
    ax.tick_params(labelsize=8,length=0,pad=4,color='#45596c')
    for line in ax.spines.values():
        line.set_visible(False)
    ax.set_title(title,loc='left',pad=26,fontsize=13,color='#162e39',weight='bold')
    for j,kit in enumerate('AB'):
        prefix='hallA' if kit=='A' else ('hall2B0' if '/' in suffix else 'hallB0')
        d=root/f'{prefix}-candidate-{suffix}'
        a=json.loads((d/'trial.json').read_text())
        z=json.loads((d/'score.json').read_text())
        assert z['success'] and z['scene']==base and z['contact'] is False
        meta=(a['target'],a['coast'],a['profile'])
        if j==0:expected=meta
        else: assert meta==expected
        occ=[]
        p=np.loadtxt(d/'pose.csv',delimiter=',')
        p=p[p[:,0]>=a['start']]
        if j==1:
            log=(d.parent if '/' in suffix else d)/'launch.log'
            for t,x,y in re.findall(r'\[([0-9.]+)\]: Observed approach ([-0-9.]+) ([-0-9.]+)',log.read_text()):
                if 0<float(t)-a['start']<=a['elapsed']:
                    occ.append((float(x),float(y)))
        for x,y in occ:
            ax.scatter(x,y,s=103,edgecolors=palette[1],facecolors='none',lw=1.55,zorder=6)
        ax.plot(p[:,1],p[:,2],color=palette[j],lw=2.5 if j==0 else 2.1,ls='-' if j==0 else '--')
        ax.scatter(*p[0,1:3],s=28,color='#22364e',zorder=5)
        ax.scatter(*a['target'],s=62,color='#9c225b',marker='x',lw=2.3,zorder=5)
        ax.text(.003+.515*j,1.035,f"{kit}   {z['elapsed']:.1f} s    {z['distance']:.1f} m    停 {z['pauses']} 次",
                transform=ax.transAxes,fontsize=9.5,color=palette[j])
        rows.append(dict(kit=kit,record=str(d.relative_to(root)),picks=len(occ),
                         **{k:z[k] for k in ['success','contact','elapsed','distance','turn','pauses','idle_interior','clearance','truth_error','hard']}))
fig.text(.055,.019,'下排为同一次会话里分别下发的两个目标。停顿只计运动中间至少 0.25 秒的静止。图中为模拟真值轨迹，未使用比赛地图。',fontsize=10,color='#45596c')
fig.savefig(dest/'paired.png',dpi=125)
with (dest/'paired.csv').open('w') as f:
    out=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
    out.writeheader()
    out.writerows(rows)
