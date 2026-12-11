"""Plot measured trajectories against hidden truth after closing the planner, and tabulate all trials."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from worlds import WORLDS, WORLDS_HOLDOUT, _GEOMETRY


def write_comparison(root, records, kinds, worlds):
    def table(headers, rows):
        return '\n'.join('| ' + ' | '.join(map(str, row)) + ' |'
                         for row in [headers, ['---'] * len(headers), *rows])

    def completed(row):
        return row['status'] == 'reached_stopped'

    def outcome(row):
        if completed(row):
            return f"{row['sim_seconds']:.1f}"
        return {'time_limit': '超时', 'no_reachable_observed_goal_or_frontier': '无可派目标'}.get(
            row['status'], row['status'])

    per_case = {(r['scene'], r['native']): r for r in records}
    matrix = [[s, *[outcome(per_case[s,k]) if (s,k) in per_case else '未测' for k in kinds]]
              for s in worlds]
    motion, runtime = [], []
    for kind in kinds:
        group = [r for r in records if r['native'] == kind]
        accepted = [r for r in group if completed(r)]
        moving = sum(r['distance_m'] for r in accepted)
        success = lambda scenes: f"{sum(r['scene'] in scenes for r in accepted)}/{sum(r['scene'] in scenes for r in group)}"
        peak = lambda name: max(r[name] for r in group if r[name] is not None)
        clearance = [r['min_truth_clearance_m'] for r in accepted if r['min_truth_clearance_m'] is not None]
        motion.append([kind, success(WORLDS), success(WORLDS_HOLDOUT),
                       f"{sum(r['stops'] for r in accepted)/len(accepted):.1f}" if accepted else '—',
                       f"{sum(r['steering_reversals'] for r in accepted)/len(accepted):.1f}" if accepted else '—',
                       f"{sum(r['reverse_m'] for r in accepted):.2f}" if accepted else '—',
                       f"{min(clearance)*100:.1f}" if clearance else '—',
                       f"{sum(r['discovered_area_m2'] for r in accepted)/moving:.2f}" if moving else '—',
                       sum(r['guard_rejections'] for r in group)])
        runtime.append([kind, f"{peak('control_p95_ms'):.2f}", f"{peak('plan_p95_ms'):.2f}",
                        f"{peak('plan_max_ms'):.1f}", f"{peak('sim_cycle_p95_ms'):.1f}",
                        f"{peak('sim_cycle_max_ms')/1000:.2f}", f"{peak('native_peak_rss_kib')/1024:.1f}",
                        f"{100*sum(r['native_process_cpu_s'] for r in group)/sum(r['wall_seconds'] for r in group):.1f}"])
    sections = [
        '# Jetson 在线闭环对照',
        '每个基准起点每个组合运行一次，另有独立的起点扰动复测。下表数字为进入目标容差并降至低速阈值的模拟秒数。超时上限 180 s。“无可派目标”表示调度器在当时观测及排除记录下用尽候选。后两组建筑为留出布局。',
        table(['场景', *kinds], matrix),
        '## 完成率与运动',
        '停车次数与转向翻转取已完成场景的平均，倒车里程取已完成场景合计，净距取这些场景的真值下界最小值。单位里程新增观测面积按已完成场景总里程加权。最后一列计入失败场景，表示仿真制动扫掠检查的拦截周期数。',
        table(['候选','主场景','留出','平均停车','平均转向翻转','倒车 m','最小净距 cm','观测 m²/m','拦截周期'],motion),
        '## 计算耗时与资源',
        'P95 是各场景调用 P95 的最大值。整轮周期包括仿真、扫描、地图转换、任务调度和插件通信，首次含配置与预计算。原生 CPU 为插件进程累计 CPU 秒除以测试累计墙钟秒，100% 表示一个核心。RSS 仅含插件进程；宿主还有并行研究任务。各计时范围和每组最大值见 trials.csv。',
        table(['候选','控制 P95 ms','规划 P95 ms','规划最慢 ms','整周期 P95 ms','整周期最慢 s','峰值 RSS MiB','CPU 单核 %'],runtime)]
    (root/'comparison.md').write_text('\n\n'.join(sections)+'\n')


def summarize(root):
    worlds = {**WORLDS, **WORLDS_HOLDOUT}
    paths, records = {}, []
    for summary_path in sorted(root.glob('*/*/summary.json')):
        trial = json.loads(summary_path.read_text())
        scene, kind = trial['scene'], trial['native']
        if scene not in worlds:
            continue
        track = np.atleast_1d(np.genfromtxt(summary_path.parent/'track.csv', delimiter=',', names=True))
        lines = np.column_stack([track[key] for key in ('x','y')])
        route = np.vstack([worlds[scene].start[:2], lines])
        paths[kind,scene] = route
        separation = np.linalg.norm(route - worlds[scene].goal[:2],axis=1)
        records.append(dict(trial, furthest_extra_distance_m=float(separation.max()-separation[0])))
    if not records:
        raise ValueError('no completed trials')
    kinds = sorted({r['native'] for r in records})
    write_comparison(root, records, kinds, worlds)
    with (root/'trials.csv').open('w') as out:
        writer = csv.DictWriter(out, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    fig, axes = plt.subplots(3, 4, figsize=(15,10), constrained_layout=True)
    palette = {kind: plt.cm.tab10(i) for i,kind in enumerate(kinds)}
    for ax, (name,world) in zip(axes.flat,worlds.items()):
        points = [world.start[:2], world.goal[:2]]
        for x1,x2,y1,y2 in _GEOMETRY[name]:
            ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1, color='#42505a', alpha=.62))
            points.extend([(x1,y1),(x2,y2)])
        for kind in kinds:
            key = (kind,name)
            if key in paths:
                route = paths[key]
                ax.plot(*route.T, color=palette[kind],lw=1.45,label=kind,alpha=.8)
                ax.plot(*route[-1],marker='x',ms=4,color=palette[kind])
                points.extend([route.min(axis=0),route.max(axis=0)])
        ax.scatter(*world.start[:2],c='k',s=18,zorder=3)
        ax.scatter(*world.goal[:2],c='red',marker='*',s=65,zorder=3)
        lo = np.min(points,axis=0)-.8
        hi = np.max(points,axis=0)+.8
        ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),aspect='equal',title=name)
        ax.tick_params(labelsize=8)
    for ax in list(axes.flat)[len(worlds):]:
        ax.axis('off')
    axes.flat[-1].legend([plt.Line2D([],[],color=palette[k]) for k in kinds], kinds, loc='center')
    fig.suptitle('Closed-loop simulated tracks  |  metres  |  black dot: start, star: goal, cross: stop')
    fig.savefig(root/'tracks.png',dpi=145)
    plt.close(fig)
    for k in kinds:
        trials = [r for r in records if r['native'] == k]
        print(k,len([r for r in trials if r['status']=='reached_stopped']), '/',len(trials))

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    summarize(parser.parse_args().root)
