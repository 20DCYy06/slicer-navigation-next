"""Draw the first announced path and the measured tracks. No ROS dependency."""
import argparse
from pathlib import Path
import numpy as np
from corridor import (read_case,report,previous,track,scans,transform,inside)
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D


def graph(d, path, font):
    family=FontProperties(fname=font) if font else FontProperties(
        family=['Noto Sans CJK SC','Microsoft YaHei','SimHei','Noto Sans CJK JP','sans-serif'])
    ink='#183246'
    grey='#516775'
    fig=plt.figure(figsize=(13.0,8.1),facecolor='#ffffff')
    def note(x,y,s,n=12,c=ink,**kw):
        fig.text(x,y,s,fontproperties=family,fontsize=n,color=c,**kw)
    note(.047,.935,'同一走廊，同一目标，纸箱换位后改走另一侧',22)
    note(.048,.891,'两次去程都只发一个位置目标。中间一次自行返回起点，停车期间人工挪箱，全程沿用同一张在线地图。',12,grey)
    style=[('#007a79','首次去程   L04'),('#b65421','换箱后   L06')]
    rows=report(d)
    old=track(d,0)
    fp=d['footprint']
    for k,i in enumerate((0,2)):
        v=rows[i]
        start,end,gx,gy,*_=d['request'][i]
        xoff=.048+.488*k
        color,title=style[k]
        note(xoff,.810,title,16,color)
        note(xoff,.767,'向%s绕行     %.1f 秒     %s'%('右' if not k else '左',end-start,
              '无指定中途点' if not k else '第一条计划已选左侧'),12)
        ax=fig.add_axes([xoff,.353,.424,.397],facecolor='#f6f9fa')
        z=d['cost']
        idx=previous(d['coarse'],start)
        _,_,x,y,r=d['coarse'][idx]
        ny,nx=z.shape[1:]
        layer=np.where(z[idx]==100,2,np.where(z[idx]==-1,1,0))
        ax.imshow(layer,origin='lower',extent=[x,x+nx*r,y,y+ny*r],vmin=0,vmax=2,
                  cmap=matplotlib.colors.ListedColormap(['#f6f9fa','#e0e6e9','#364d61']),interpolation='nearest')
        first=next(p for p,m in zip(d['paths'],d['plan']) if start<=m[0]<=end)
        motion=track(d,i)
        if i:
            ax.plot(old[:,2],old[:,3],color='#5d9e9a',lw=2,ls=':',alpha=.85)
        for x,y,yaw in motion[::4,2:5]:
            pts=np.column_stack(transform(x,y,yaw,*fp.T))
            ax.add_patch(Polygon(pts,closed=True,facecolor=color,edgecolor='none',alpha=.067))
        ax.plot(motion[:,2],motion[:,3],lw=2.5,color=color,zorder=4)
        ax.plot(*first[:,:2].T,color='#172b44',ls=(0,(4,2)),lw=1.45,zorder=5)
        ax.scatter(*motion[0,2:4],s=49,color='white',edgecolor=color,linewidths=2,zorder=6)
        ax.scatter(gx,gy,marker='*',s=180,facecolor='#eda823',edgecolor=ink,linewidth=.8,zorder=7)
        ax.axvline(2.5,color='#798fa0',ls=(0,(2,4)),lw=.9,zorder=1)
        if i:
            t,sx,sy,_=scans(d,start-5,start)
            region=old[(old[:,2]>=1.5)&(old[:,2]<=3.5),2:5]
            hit=inside(sx,sy,region,fp)
            ax.scatter(sx[hit],sy[hit],s=6,color='#ed444d',lw=0,zorder=8)
        ax.set_xlim(-.38,5.14)
        ax.set_ylim(-1.54,1.54)
        ax.set_xticks(np.arange(0,6))
        ax.set_yticks([-1,0,1])
        ax.tick_params(labelsize=11,color='#b0bec9',labelcolor=grey)
        for spine in ax.spines.values(): spine.set_color('#d5e1e6')
        ax.set_xlabel('沿走廊距离  x（米）',fontproperties=family,color=grey)
        sign='左' if i else '右'
        note(xoff,.271,'过 x = 2.5 米截面     计划偏%s %.2f 米     实走偏%s %.2f 米'%
             (sign,abs(v['plan_y_at_2p5m']),sign,abs(v['actual_y_at_2p5m'])),12,ink)
    handles=[Line2D([],[],color='#172b44',ls='--',label='首次全局计划'),
             Line2D([],[],color='#007a79',lw=3,label='实走轨迹（对应图色）'),
             Line2D([],[],color='#364d61',marker='s',ls='',label='占用格'),
             Line2D([],[],color='#e0e6e9',marker='s',ls='',label='未知格'),
             Line2D([],[],color='#eda823',marker='*',markersize=12,ls='',label='固定目标'),
             Line2D([],[],color='#ed444d',marker='.',markersize=10,ls='',label='落入旧车体区域的扫描点')]
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.177),ncol=6,frameon=False,
               prop=family,handlelength=1.8,columnspacing=1.5)
    note(.048,.113,'换箱后，发点前 5 秒的 50 帧扫描均在旧路线的车体占据区内看到回波。第一条新计划早于实测起动约 %.2f 秒。'%(
        rows[-1]['first_motion_s']-rows[-1]['plan_s']),12)
    note(.048,.068,'底图取发点前最后一张全局代价图，仅标占用和未知。右图虚点线为旧路线。实走取车载 map 位姿，浅色带示意车体通过范围。',10.4,grey)
    note(.048,.033,'2026-12-22    实验室 B     0.20 m/s     无预建地图     现场确认换侧、无干预     未做独立真值定位',10.4,grey)
    fig.savefig(path,dpi=145)
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('case',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--font')
    a=p.parse_args()
    graph(read_case(a.case),a.out,a.font)
