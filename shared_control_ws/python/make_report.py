#!/usr/bin/env python3
"""从原始实验生成图表、统计、动画和可浏览报告；不重新训练或筛除失败。"""
import argparse
import base64
import csv
import hashlib
import html
import json
import tempfile
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyBboxPatch
from matplotlib.animation import FuncAnimation, PillowWriter

METHODS = ['manual', 'fixed', 'rule', 'sac']
NAMES = {'manual':'纯人工', 'fixed':'固定权重', 'rule':'规则权重', 'sac':'SAC 动态权重'}
COLORS = {'manual':'#337ab7', 'fixed':'#e69f00', 'rule':'#009e73', 'sac':'#b65da8'}
EXPS = {1:'无障碍跟随', 2:'单障碍共享控制', 3:'未见多障碍及变化指令'}


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def values(rows, key):
    return np.array([float(row[key]) for row in rows])


def smooth(y, width=20):
    return np.array([np.mean(y[max(0,i-width+1):i+1]) for i in range(len(y))])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    root = args.run.resolve()
    if (root/'evaluation/fixed_tuned').exists():
        METHODS.insert(2,'fixed_tuned')
        NAMES['fixed_tuned']='固定（验证集选权）'
        COLORS['fixed_tuned']='#5d6980'
    figures, tables = root/'figures', root/'tables'
    figures.mkdir(exist_ok=True); tables.mkdir(exist_ok=True)
    # 系统中文字体为 TTC 集合；提取一个 TrueType 面，避免旧版 Matplotlib PDF 子集化失败。
    from fontTools.ttLib import TTFont
    font_temp = tempfile.TemporaryDirectory(prefix='shared_report_font_')
    font_path = Path(font_temp.name)/'report.ttf'
    font = TTFont('/usr/share/fonts/truetype/wqy/wqy-microhei.ttc',fontNumber=0)
    for record in font['name'].names:
        if record.nameID in [1,4,6,16]:
            record.string = 'SharedReportCJK'.encode(record.getEncoding())
    font.save(font_path)
    font_manager.fontManager.addfont(str(font_path))
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(font_path)).get_name()
    plt.rcParams.update({'axes.unicode_minus':False, 'pdf.fonttype':42, 'font.size':10})
    caption_rows, records = [], []
    paths = sorted((root/'evaluation').glob('*/episodes.csv'))
    if not paths:
        raise RuntimeError('No evaluation data')
    for path in paths:
        for row in read_csv(path):
            row['run'] = path.parent.name
            if path.parent.name=='fixed_tuned':row['method']='fixed_tuned'
            records.append(row)
    # 防止把重复基线当作新增独立试验。
    keys = [(r['experiment'],r['method'],r['training_seed'],r['seed']) for r in records]
    if len(set(keys)) != len(keys):
        raise RuntimeError('Duplicated evaluation records')
    write_csv(tables/'all_episodes.csv', records)
    protocol = (root/'protocol.yaml').read_text()
    summary, paired = [], []
    bootstrap_rng = np.random.default_rng(20261203)
    for experiment in EXPS:
        for method in METHODS:
            group = [r for r in records if int(r['experiment'])==experiment and r['method']==method]
            successes = [r for r in group if r['outcome']=='success']
            summary.append({
                'experiment':experiment, 'method':method, 'rollouts':len(group),
                'unique_scenes':len({r['seed'] for r in group}),
                'training_seeds':len({r['training_seed'] for r in group}) if method=='sac' else 0,
                'success_rate':sum(r['outcome']=='success' for r in group)/len(group),
                'guarded_stop_rate':sum(r['outcome']=='guarded_stop' for r in group)/len(group),
                'timeout_rate':sum(r['outcome']=='timeout' for r in group)/len(group),
                'mean_tracking_rmse_m':float(values(group,'tracking_rmse').mean()),
                'mean_correction_integral_m':float(values(group,'correction_integral').mean()),
                'mean_alpha':float(values(group,'mean_alpha').mean()),
                'success_only_mean_time_s':float(values(successes,'time').mean()) if successes else '',
            })
        # 同一场景的差值；同时对训练种子和场景重采样，不将 60 回合当作 60 个独立场景。
        rule = {r['seed']:float(r['outcome']=='success') for r in records
                if int(r['experiment'])==experiment and r['method']=='rule'}
        seed_ids = sorted({r['training_seed'] for r in records if r['method']=='sac'})
        scene_ids = sorted(rule)
        matrix = np.array([[float(next(r for r in records if int(r['experiment'])==experiment
                                      and r['method']=='sac' and r['training_seed']==seed
                                      and r['seed']==scene)['outcome']=='success')-rule[scene]
                            for scene in scene_ids] for seed in seed_ids])
        draws=[]
        for _ in range(5000):
            policies=bootstrap_rng.integers(len(seed_ids),size=len(seed_ids))
            scenes=bootstrap_rng.integers(len(scene_ids),size=len(scene_ids))
            draws.append(matrix[np.ix_(policies,scenes)].mean())
        low,high=np.percentile(draws,[2.5,97.5])
        paired.append({'experiment':experiment,'success_rate_difference':float(matrix.mean()),
                       'exploratory_95_low':float(low),'exploratory_95_high':float(high),
                       'unique_scenes':len(scene_ids),'training_seeds':len(seed_ids),
                       'bootstrap_draws':5000})
    for row in paired:row['comparator']='rule'
    if 'fixed_tuned' in METHODS:
        for experiment in EXPS:
            baseline={r['seed']:float(r['outcome']=='success') for r in records if int(r['experiment'])==experiment and r['method']=='fixed_tuned'}
            scene_ids=sorted(baseline)
            matrix=np.array([[float(next(r for r in records if int(r['experiment'])==experiment and r['method']=='sac' and r['training_seed']==seed and r['seed']==scene)['outcome']=='success')-baseline[scene] for scene in scene_ids] for seed in seed_ids])
            draws=[]
            for _ in range(5000):
                policies=bootstrap_rng.integers(len(seed_ids),size=len(seed_ids));draw_scenes=bootstrap_rng.integers(len(scene_ids),size=len(scene_ids))
                draws.append(matrix[np.ix_(policies,draw_scenes)].mean())
            low,high=np.percentile(draws,[2.5,97.5])
            paired.append({'experiment':experiment,'success_rate_difference':float(matrix.mean()),'exploratory_95_low':float(low),'exploratory_95_high':float(high),'unique_scenes':len(scene_ids),'training_seeds':len(seed_ids),'bootstrap_draws':5000,'comparator':'fixed_tuned'})
    write_csv(tables/'summary.csv',summary);write_csv(tables/'paired_bootstrap.csv',paired)

    def save(fig, name, caption):
        fig.savefig(figures/(name+'.png'),dpi=250,bbox_inches='tight')
        fig.savefig(figures/(name+'.pdf'),bbox_inches='tight')
        plt.close(fig)
        caption_rows.append({'file':name+'.png','caption':caption})

    from model_scene import render_model_scene
    model_seed=min(s['seed'] for s in json.loads((root/'evaluation/baselines/scenes.json').read_text()) if s['experiment']==2)
    model_scene=next(s for s in json.loads((root/'evaluation/baselines/scenes.json').read_text()) if s['experiment']==2 and s['seed']==model_seed)
    model_trace=read_csv(root/'evaluation/sac_seed0/traces'/f'exp2_{model_seed}_sac.csv')
    model_fig,meshes=render_model_scene(model_scene,model_trace)
    save(model_fig,'00_model_scene','原始URDF正运动学与STL网格离线渲染；从臂渲染FK已与MoveIt核对。两模型为初始姿态，紫线是固定测试场景的SAC轨迹。模型按原始网格绘制，展示与碰撞计算分开。非RViz截图、非实机照片。')
    (root/'rendered_assets.json').write_text(json.dumps(meshes,indent=2))

    # 图 1：按实际代码连接关系绘制，而非声称完成的理论框架。
    fig,ax=plt.subplots(figsize=(13,6));ax.set(xlim=(0,13),ylim=(0,6));ax.axis('off')
    boxes=[(0.2,3.5,2.2,1.2,'虚拟 Omni 主手\n有界 IK → FK 位移'),
           (3,3.5,2.1,1.2,'相对映射 / 低通\n人工速度 v_h'),
           (3,1,2.1,1.2,'局部障碍引导\n自主建议 v_a'),
           (6,1,2,1.2,'SAC 策略\n44维观测 → 权重'),
           (6,3.5,2,1.2,'共享融合\n(1−α)v_h + αv_a'),
           (9,3.5,3.5,1.2,'AUBO 雅可比 / 关节限制\nMoveIt 离散碰撞检查'),
           (9,1,3.5,1.2,'实际从臂运动与诊断\n拒绝候选 ≠ 已发生碰撞')]
    for i,(x,y,w,h,text) in enumerate(boxes):
        ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0.08',facecolor='#ecf3fa' if i!=5 else '#ffe9df',edgecolor='#51677a'))
        ax.text(x+w/2,y+h/2,text,ha='center',va='center')
    for start,end in [((2.5,4.1),(2.9,4.1)),((5.2,4.1),(5.9,4.1)),((5.2,1.6),(5.9,1.6)),((7,2.3),(7,3.4)),((8.1,4.1),(8.9,4.1)),((10.7,3.4),(10.7,2.3)),((4.1,2.3),(6,3.5))]:
        ax.annotate('',xy=end,xytext=start,arrowprops={'arrowstyle':'->','lw':1.5})
    ax.set_title('原型系统实际结构：强化学习只学习共享权重',fontsize=15)
    save(fig,'01_architecture','依据当前实现绘制的结构图。自主速度场为工程规则，SAC 学习其融合权重；不是端到端关节策略，也没有形式化安全保证。')

    # 图 2：三个训练种子全部展示，移动平均窗口固定，不筛选回报。
    fig,axes=plt.subplots(1,3,figsize=(14,4))
    for directory in sorted((root/'training').glob('seed[0-9]*')):
        if not directory.is_dir():
            continue
        logs=[json.loads(line) for line in (directory/'training.jsonl').read_text().splitlines()]
        x=values(logs,'step')/1000
        axes[0].plot(x,smooth(values(logs,'return')),label=directory.name)
        axes[1].plot(x,smooth([float(r['success'] and not r['blocked']) for r in logs])*100)
        measured=[r for r in logs if 'temperature' in r]
        axes[2].plot(values(measured,'step')/1000,smooth(values(measured,'temperature')))
    for ax,title,ylabel in zip(axes,['训练回报','训练回合成功比例','SAC 熵温度（不是共享权重）'],['回报','成功比例（%）','温度']):
        ax.set(title=title,xlabel='训练步数（千步）',ylabel=ylabel);ax.grid(alpha=.25)
    axes[0].legend();fig.tight_layout()
    save(fig,'02_training_curves','全部3个种子的完整训练回合日志；曲线为20回合后向移动平均。训练回合分布混合且有探索噪声，不是独立测试成绩。温度与共享权重 alpha 含义不同。')

    fig,ax=plt.subplots(figsize=(10,5));x=np.arange(3);width=.15;center=(len(METHODS)-1)/2
    for j,method in enumerate(METHODS):
        means=[next(r for r in summary if r['experiment']==exp and r['method']==method)['success_rate']*100 for exp in EXPS]
        ax.bar(x+(j-center)*width,means,width,label=NAMES[method],color=COLORS[method],alpha=.85)
        for i,mean in enumerate(means):ax.text(x[i]+(j-center)*width,mean+1,f'{mean:.1f}',ha='center',fontsize=8)
        if method=='sac':
            for i,exp in enumerate(EXPS):
                rates=[]
                for seed in ['0','1','2']:
                    g=[r for r in records if int(r['experiment'])==exp and r['method']=='sac' and r['training_seed']==seed]
                    rates.append(np.mean([r['outcome']=='success' for r in g])*100)
                ax.scatter(np.repeat(x[i]+center*width,3)+[-.025,0,.025],rates,c='black',s=15,zorder=5)
    ax.set_xticks(x);ax.set_xticklabels(list(EXPS.values()));ax.set(ylabel='到达成功率（%）',ylim=(0,115),title='三个实验的配对评估（黑点为 SAC 各训练种子）')
    ax.legend(ncol=4,loc='upper right');ax.grid(axis='y',alpha=.2);fig.tight_layout()
    save(fig,'03_success_rates','每组20个相同场景。基线各20回合；SAC为3种子×20回合。黑点显示种子结果，不是置信区间。基线不重复计数。成功要求15 mm以内且未触发保护。')

    fig,axes=plt.subplots(1,3,figsize=(14,4),sharey=True)
    for ax,exp in zip(axes,EXPS):
        bottom=np.zeros(len(METHODS))
        for key,label,color in [('success_rate','成功','#4eaa78'),('guarded_stop_rate','保护拒绝','#d97762'),('timeout_rate','超时','#a4abb2')]:
            rates=np.array([next(r for r in summary if r['experiment']==exp and r['method']==m)[key]*100 for m in METHODS])
            ax.bar(range(len(METHODS)),rates,bottom=bottom,label=label,color=color);bottom+=rates
        ax.set_xticks(range(len(METHODS)));ax.set_xticklabels([NAMES[m].replace('权重','') for m in METHODS],rotation=20)
        ax.set_title(EXPS[exp]);ax.set_ylim(0,100)
    axes[0].set_ylabel('回合比例（%）');axes[-1].legend(loc='upper right');fig.tight_layout()
    save(fig,'04_outcomes','全部失败均保留。保护拒绝为潜在碰撞或限位候选被阻止，不是发生碰撞，也不是自主避障成功；超时上限8秒。')

    scene_file=root/'evaluation/baselines/scenes.json'
    scenes=json.loads(scene_file.read_text())
    selection=[]
    def trace(exp,seed,method):
        directory='sac_seed0' if method=='sac' else ('fixed_tuned' if method=='fixed_tuned' else 'baselines')
        file_method='fixed' if method=='fixed_tuned' else method
        return read_csv(root/'evaluation'/directory/'traces'/f'exp{exp}_{seed}_{file_method}.csv')
    def plot_case(exp,seed,name):
        scene=next(s for s in scenes if s['experiment']==exp and s['seed']==seed)
        start=np.array(scene['start']);objects=np.array(scene['obstacles']).reshape(-1,4)
        fig=plt.figure(figsize=(14,4.5));axes=[fig.add_subplot(131,projection='3d'),fig.add_subplot(132),fig.add_subplot(133)]
        u,v=np.mgrid[0:2*np.pi:24j,0:np.pi:12j]
        for object in objects:
            center=(object[:3]-start)*100;r=object[3]*100
            axes[0].plot_surface(center[0]+r*np.cos(u)*np.sin(v),center[1]+r*np.sin(u)*np.sin(v),center[2]+r*np.cos(v),color='tomato',alpha=.2,linewidth=0)
            for ax,(a,b) in zip(axes[1:],[(0,1),(1,2)]):ax.add_patch(Circle((center[a],center[b]),r,color='tomato',alpha=.2))
        longest=max([trace(exp,seed,m) for m in METHODS],key=len)
        intent=np.column_stack([values(longest,'target_'+a) for a in 'xyz']);intent=(intent-start)*100
        axes[0].plot(*intent.T,'k--',label='主端目标')
        for ax,(a,b) in zip(axes[1:],[(0,1),(1,2)]):ax.plot(intent[:,a],intent[:,b],'k--',label='主端目标')
        for method in METHODS:
            rows=trace(exp,seed,method);p=np.column_stack([values(rows,a) for a in 'xyz']);p=(p-start)*100
            outcome=next(r['outcome'] for r in records if int(r['experiment'])==exp and int(r['seed'])==seed and r['method']==method and (method!='sac' or r['training_seed']=='0'))
            label=NAMES[method]+' / '+{'success':'成功','guarded_stop':'保护拒绝','timeout':'超时'}[outcome]
            axes[0].plot(*p.T,color=COLORS[method],label=label)
            for ax,(a,b) in zip(axes[1:],[(0,1),(1,2)]):ax.plot(p[:,a],p[:,b],color=COLORS[method]);ax.plot(p[-1,a],p[-1,b],'o',color=COLORS[method])
        axes[0].set(xlabel='X (cm)',ylabel='Y (cm)',zlabel='Z (cm)',title='三维轨迹')
        for ax,(a,b),title in zip(axes[1:],[(0,1),(1,2)],['XY 投影','YZ 投影']):
            ax.set(xlabel='XYZ'[a]+' (cm)',ylabel='XYZ'[b]+' (cm)',title=title);ax.axis('equal');ax.grid(alpha=.2)
        axes[0].legend(fontsize=7,loc='upper left');fig.suptitle(f'{EXPS[exp]}：固定场景种子 {seed}；SAC 训练种子 0')
        fig.tight_layout();save(fig,name,f'固定场景{seed}，SAC固定用训练种子0。圆形仅为障碍投影，投影穿过圆不代表三维碰撞；统计见全部回合表。不是RViz截图。')
        return scene
    for exp in [2,3]:
        seed=min(s['seed'] for s in scenes if s['experiment']==exp)
        plot_case(exp,seed,f'0{exp+3}_fixed_case')
        selection.append({'figure':f'0{exp+3}_fixed_case','experiment':exp,'scene_seed':seed,'policy_seed':0,'rule':'smallest predeclared evaluation scene seed, regardless of outcome'})
    successes=sorted(int(r['seed']) for r in records if r['experiment']=='2' and r['method']=='sac' and r['training_seed']=='0' and r['outcome']=='success')
    selected=successes[0] if successes else min(s['seed'] for s in scenes if s['experiment']==2)
    plot_case(2,selected,'07_single_success_example')
    selection.append({'figure':'07_single_success_example','experiment':2,'scene_seed':selected,'policy_seed':0,'rule':'first successful SAC(seed0) scene in numeric order; illustrative case, not aggregate evidence'})
    (root/'case_selection.json').write_text(json.dumps(selection,indent=2))

    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
    for method in METHODS:
        rows=trace(2,selected,method);t=values(rows,'time')
        axes[0].plot(t,values(rows,'alpha'),label=NAMES[method],color=COLORS[method])
        axes[1].plot(t,values(rows,'correction'),color=COLORS[method])
        axes[2].plot(t,values(rows,'tip_clearance')*100,color=COLORS[method])
    axes[0].set(ylabel='自主权重 α',ylim=(-.03,1.03),title=f'自主贡献与障碍间距：场景 {selected}，SAC 种子0');axes[0].legend(ncol=4)
    axes[1].set_ylabel('实际仲裁修正 (m/s)');axes[2].set(ylabel='末端包络间距 (cm)',xlabel='时间 (s)');axes[2].axhline(0,c='red',ls='--')
    for ax in axes:ax.grid(alpha=.25)
    fig.tight_layout();save(fig,'08_intervention_timeseries','所施加修正为 |v_mixed-v_human|，与单看 alpha 不同。距离为末端25 mm球形包络至障碍表面的离散距离，不代表全身距离。曲线终止可能是成功、保护拒绝或超时。')

    exp1=min(s['seed'] for s in scenes if s['experiment']==1)
    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True)
    for method in METHODS:
        rows=trace(1,exp1,method);t=values(rows,'time')
        error=np.linalg.norm(np.column_stack([values(rows,a)-values(rows,'target_'+a) for a in 'xyz']),axis=1)
        axes[0].plot(t,error*100,color=COLORS[method],label=NAMES[method])
        axes[1].plot(t,values(rows,'alpha'),color=COLORS[method])
        axes[2].plot(t,values(rows,'correction'),color=COLORS[method])
    axes[0].set(ylabel='相对移动目标误差 (cm)',title=f'无障碍意图保持：场景 {exp1}（重合曲线属预期）');axes[0].legend(ncol=4)
    axes[1].set_ylabel('自主权重 α');axes[2].set(ylabel='实际仲裁修正 (m/s)',xlabel='时间 (s)')
    for ax in axes:ax.grid(alpha=.25)
    axes[2].set_ylim(0,.001)
    fig.tight_layout();save(fig,'09_free_space_intent','自主建议在无障碍时按定义等于人工速度，所以轨迹相同不足以证明学会不介入。必须同时观察权重和实际修正；本图可能显示SAC权重仍非零。')

    fig,ax=plt.subplots(figsize=(9,6))
    means=np.array([r['success_rate_difference'] for r in paired])*100
    low=np.array([r['exploratory_95_low'] for r in paired])*100
    high=np.array([r['exploratory_95_high'] for r in paired])*100
    ax.errorbar(means,range(len(paired)),xerr=[means-low,high-means],fmt='o',capsize=5)
    ax.set_yticks(range(len(paired)));ax.set_yticklabels([EXPS[r['experiment']]+' / '+NAMES[r['comparator']] for r in paired]);ax.axvline(0,c='gray',ls='--')
    ax.set(xlabel='SAC − 对照方法成功率差（百分点）',title='配对改进与探索性 95% bootstrap 区间');ax.grid(alpha=.2)
    fig.tight_layout();save(fig,'10_paired_uncertainty','5000次同时重采样训练种子和配对场景，固定重采样种子。仅3训练种子、20场景，区间是探索性不确定性量化，不构成统计优越性或因果安全保证。')

    # 动画直接使用保存的轨迹，不重新采样或绘制虚构运动。
    rows=trace(2,selected,'sac');scene=next(s for s in scenes if s['experiment']==2 and s['seed']==selected)
    start=np.array(scene['start']);p=(np.column_stack([values(rows,a) for a in 'xyz'])-start)*100
    target=(np.column_stack([values(rows,'target_'+a) for a in 'xyz'])-start)*100
    fig,ax=plt.subplots(figsize=(6,5))
    for obj in scene['obstacles']:
        c=(np.array(obj[:3])-start)*100;ax.add_patch(Circle((c[1],c[2]),obj[3]*100,color='tomato',alpha=.3))
    ax.plot(target[:,1],target[:,2],'k--',label='主端目标');line,=ax.plot([],[],color=COLORS['sac'],label='SAC实际轨迹');dot,=ax.plot([],[],'o',color=COLORS['sac'])
    bounds=np.vstack([p[:,1:3],target[:,1:3]]);ax.set(xlim=(bounds[:,0].min()-5,bounds[:,0].max()+5),ylim=(bounds[:,1].min()-7,bounds[:,1].max()+7),xlabel='Y (cm)',ylabel='Z (cm)');ax.legend();ax.grid(alpha=.2)
    frames=np.unique(np.linspace(0,len(rows)-1,min(80,len(rows))).astype(int))
    def update(index):
        line.set_data(p[:index+1,1],p[:index+1,2]);dot.set_data([p[index,1]],[p[index,2]])
        ax.set_title(f'原始轨迹回放：t={float(rows[index]["time"]):.2f}s，α={float(rows[index]["alpha"]):.2f}')
        return line,dot
    animation=FuncAnimation(fig,update,frames=frames,interval=100)
    animation.save(figures/'11_trajectory_replay.gif',writer=PillowWriter(fps=10));plt.close(fig)
    caption_rows.append({'file':'11_trajectory_replay.gif','caption':'保存轨迹的YZ投影动画，按样本等间隔显示，播放速度不等同仿真墙钟时间；不是动力学或RViz录屏。'})
    write_csv(tables/'figure_captions.csv',caption_rows)
    summary_html='<table><tr><th>实验</th><th>方法</th><th>回合/独立场景</th><th>成功率</th><th>保护拒绝</th><th>超时</th></tr>'
    for r in summary:
        summary_html+=f'<tr><td>{EXPS[r["experiment"]]}</td><td>{NAMES[r["method"]]}</td><td>{r["rollouts"]}/{r["unique_scenes"]}</td><td>{r["success_rate"]:.1%}</td><td>{r["guarded_stop_rate"]:.1%}</td><td>{r["timeout_rate"]:.1%}</td></tr>'
    summary_html+='</table>'
    gallery=''
    for row in caption_rows:
        file=figures/row['file'];mime='image/gif' if file.suffix=='.gif' else 'image/png'
        encoded=base64.b64encode(file.read_bytes()).decode()
        gallery+=f'<figure><img src="data:{mime};base64,{encoded}"><figcaption>{html.escape(row["caption"])}</figcaption></figure>'
    limitations='开发性全运动学仿真，合成主手输入；尚无真人研究、接触动力学或形式化安全证明。仅3训练种子和20个独立测试场景。复杂场景未由全局规划器筛选可行性，不能把每个失败都归于策略。当前自主引导主要针对末端，全身只做离散碰撞拒绝。当前数据已被查看，正式最终评估需另留新场景。'
    page=f'<!doctype html><meta charset="utf-8"><title>共享控制仿真学习报告</title><style>body{{font-family:sans-serif;max-width:1100px;margin:30px auto;line-height:1.7}}img{{max-width:100%}}table{{border-collapse:collapse;width:100%}}td,th{{border:1px solid #bbb;padding:6px}}figure{{margin:35px 0}}.note{{background:#fff3d8;padding:16px}}</style><h1>共享控制仿真：开发性实验与学习材料</h1><p class="note">{limitations}</p><p>总计 {len(records)} 个回合；3种子各训练20,000步。全部失败保留。基线不复制成更多独立样本；另有120个验证回合用于从预设网格选取固定权重，不使用测试成绩选权。</p>{summary_html}<h2>图表与解释</h2>{gallery}<h2>固定协议</h2><pre>{html.escape(protocol)}</pre><p>原始CSV、逐帧轨迹、训练日志、模型、source快照及统计表均在本目录。图表脚本：python/make_report.py。</p>'
    (root/'学习报告.html').write_text(page)
    (root/'results_summary.json').write_text(json.dumps({'rollouts':len(records),'summary':summary,'paired':paired,'limitations':limitations},ensure_ascii=False,indent=2))
    manifest={str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*') if p.is_file() and p.name!='SHA256SUMS.json'}
    (root/'SHA256SUMS.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print('Report:',root/'学习报告.html','figures:',len(caption_rows),'rollouts:',len(records))


if __name__=='__main__':
    main()
