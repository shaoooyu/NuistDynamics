"""Render the completed screening results; no device interaction."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent

def main():
    d=json.loads((HERE/'full.json').read_text())
    p=json.loads((HERE/'production_profiles.json').read_text())
    names=['current','g0.65_f2.0','g0.85_f2.0']
    labels={'hold060':'持续加载0.60','hold60s':'60秒持载0.50','slow_load_release':'慢加载/快撤载',
        'contact':'接触冲击','hesitant':'二次接触','push':'短推','offset_reverse':'零偏+初始轮速',
        'contact_mass':'接触+刚度/惯量增加','hesitant_mass':'二次接触+刚度/惯量增加','contact_delay8':'接触+8ms额外时延'}
    lines=['# 快补偿联合筛选与三档实现',
        '', '日期：2026-11-30。限定仅动量轮；用户补充“简单测试正常、未采集数据”记为操作反馈，不添加虚构实测记录。本轮没有连接车辆、烧录或启动电机。',
        '', '## 结论与实现',
        '', '保留当前LQR172、轮速反馈1.5倍、response=1和平衡参考0.4Hz，新增 `fast.profile` 三个可运行档位。默认0，不自动启用更强候选。',
        '', '|档位|快补偿增益|两级低通Hz|用途|','|---|---:|---:|---|',
        '|0|0.65|1.6|原实测档，旧配置迁移到此档|',
        '|1|0.65|2.0|推荐先上机：只缩短快估计的滤波滞后|',
        '|2|0.85|2.0|更强候选，1档正常后再测|',
        '', '两级相同一阶低通的低频群延迟近似为 `2/(2πfc)`，从1.6Hz到2Hz约由199ms变为159ms，减少约40ms；这不是实机响应时间保证。输出记忆、0.60Nm补偿目标界、1.60Nm总输出界、参考范围和行进/辨识门控不扩大。`fast.mode` 独立决定OFF/SHADOW/ON，`fast.profile` 不是激励辨识编号。',
        '', '## 筛选方法',
        '', '13候选×21个按归一化参数空间覆盖选取的模型×10场景初筛，共2730条轨迹；5候选×全部255模型×10场景复核，共12750条。调用生产C内核，候选只在临时源码中改动快补偿宏或已有参考带宽参数。非成功轨迹不纳入峰值改善统计。',
        '', '模型是之前辨识得到的命令等效集合，未重估真实重心。额外质量场景指定ΔG=12、ΔJ=0.635；没有标定物品质量，参数切换也没有包含接触瞬间的动量重置。输入波形是指定压力波形，不是本次无记录测试的重建。255模型计数不是真实失败概率。',
        '', '## 相对于当前0档的模型结果',
        '', '|场景|0档失败数|1档失败数|2档失败数|1档轮速峰值中位变化|2档轮速峰值中位变化|',
        '|---|---:|---:|---:|---:|---:|']
    for sn,label in labels.items():
        stats=[d['summaries'][n][sn] for n in names]
        lines.append(f"|{label}|{stats[0]['failed']}/255|{stats[1]['failed']}/255|{stats[2]['failed']}/255|{stats[1]['peak_rpm_change_pct']['median']:+.2f}%|{stats[2]['peak_rpm_change_pct']['median']:+.2f}%|")
    lines += ['', '1、2档在这10类场景均没有新增相对0档失败的模型。改善百分比逐模型配对后取共同成功成员中位数；不是实机收益。2档仍有失败模型，不构成任意外力可恢复的证明。',
        '', '2档持续加载轮速峰值改善的模型范围为5.87%～12.09%；接触场景为4.47%～31.69%。不是统计置信区间。部分场景2档倾角峰值仍可能小幅变大：普通接触共同成功模型最大增加约0.75%，二次接触+惯量增加约0.89%，没有用轮速单指标声称全面最优。',
        '', '### 被否决的近邻方案',
        '', '- 只把增益提高到0.85、带宽保持1.6Hz：在二次接触+惯量增加场景新增3个失败模型，故不开放这个组合。',
        '- 参考滤波从0.4Hz直接提高到0.5Hz：同一场景新增43个失败模型，接触+惯量增加又新增1个；因此本轮不加快长期参考支路。',
        '- 这说明提高增益、提高观测带宽、加快参考不是等价操作，不能仅按某次峰值越小越好选参数。',
        '', '## 执行器敏感性与生产实现复核',
        '', '额外场景使用旧评估的经验执行器假设：超过15A部分降低1.4%斜率，并叠加平滑拖拽项。这是敏感性试验，不把该简化非线性当完整FOC模型。',
        '', '|附加场景|0档失败|1档失败|2档失败|','|---|---:|---:|---:|']
    for scene in ('contact_empirical','hesitant_mass_empirical'):
        vals=[sum(x['trip_s']>=0 for x in p['stress'] if x['scene']==scene and x['profile']==i) for i in range(3)]
        lines.append(f'|{scene}|{vals[0]}/255|{vals[1]}/255|{vals[2]}/255|')
    lines += ['', '三档生产实现分别对2550条主场景轨迹与筛选版本比较，轮速峰值、倾角峰值、限幅时间和失败时刻的最大绝对差均为0，失败分类无差异。另执行1530条经验执行器轨迹，1、2档均无相对0档新增失败。源码哈希保存在production_profiles.json；原screen和开放评估结果未覆盖。',
        '', '## 高频代价',
        '', '用11月30日两条空载记录的同一实测角度、角速度、实际控制轮速输入与参考，运行各档独立输出记忆；缺样仅为回放插值。30–80s窗口用Hann窗归一化频谱计算≥8Hz力矩RMS。生产复核版本使用lqr_wheel_rad_s−rate重建控制实际输入，避免把后更新轮速当同tick输入。固定参考回放不会产生新闭环车身轨迹，不能预测真实结构共振或把该值当已测电流噪声。',
        '', '|来源|0档≥8Hz RMS|1档|相对0档|2档|相对0档|','|---|---:|---:|---:|---:|---:|']
    for source in ('shadow','on_baseline'):
        vals=[p['noise'][str(i)][source]['hf8_rms_nm']*1000 for i in range(3)]
        lines.append(f'|{source}|{vals[0]:.3f}mNm|{vals[1]:.3f}mNm|{100*(vals[1]/vals[0]-1):+.1f}%|{vals[2]:.3f}mNm|{100*(vals[2]/vals[0]-1):+.1f}%|')
    lines += ['', '因此首先试1档；2档改善更大，但高频敏感性增加更多，需要实际空载与持载数据确认。总RMS下降也不能抵消高频敏感性增加这一单独代价。',
        '', '## 工程与验证',
        '', '- fast.profile进入同一STOP配置事务、屏幕、配置哈希及采集元数据；只允许0/1/2整数。非法值、NaN、非单位response组合均拒绝。',
        '- 配置v16/65字段；Flash v17，v5～v16迁移测试通过。旧v16配置完整保留，追加profile=0，启动不自动写Flash。',
        '- type14旁路结构不变，元数据momentum_fast_v2要求完整fast.profile；旧v1固定参数元数据仍可读取。电脑工具须与主控同步更新。',
        '- 13组C测试/禁用变体通过；81项Python回归中最初1项仍断言旧64字段，更新该断言后受影响的12项套件全部通过。其余80项首次通过。',
        '- 三档Shadow输出不变、补偿/总力矩限幅、准确参考约束、reset、辨识门控、非法档位、Flash迁移及真实编码→解码→同tick补偿核验已覆盖。',
        '- Debug、Release、balance-phase、balance-latency均构建成功。Release链接RAM127816/131072B、Flash196580B；这不等于已经测量最坏栈使用或中断耗时。',
        '', '## 下一步',
        '', '命令见NEXT_TEST.md。使用原预设烧录主控，先1档空载90秒，再同物品双侧各60秒持载。保留0档一条命令回退。2档待1档记录确认后再测。无须重复要求用户先完成上轮OFF/ON对照才允许推进；但没有对照就不报告精确实机改善百分比。行进交接仍独立，暂不同时打开。',
        '', '![模型筛选结果](profiles.png)',
        '', '## 复现',
        '', '```powershell',
        'python -X utf8 experiments/2026-11-30_fast_design/analysis/joint_screen.py',
        'python -X utf8 experiments/2026-11-30_fast_design/analysis/joint_screen.py --full --candidates g0.65_f2.0 g0.85_f1.6 g0.85_f2.0 ref0.5',
        'python -X utf8 experiments/2026-11-30_fast_design/analysis/verify_profiles.py',
        'python -X utf8 experiments/2026-11-30_fast_design/analysis/make_report.py',
        '```', '']
    (HERE/'REPORT.md').write_text('\n'.join(lines),encoding='utf8')
    scenes=['hold060','hold60s','contact','contact_mass','contact_delay8']
    short=['Hold 0.60','Hold 60 s','Contact','Contact + mass','Contact + delay']
    x=np.arange(len(scenes));fig,ax=plt.subplots(1,2,figsize=(13,4.8),layout='constrained')
    for i,name in enumerate(names):
        ax[0].bar(x+(i-1)*.25,[d['summaries'][name][sn]['failed'] for sn in scenes],.25,label=f'Profile {i}')
    for i,name in enumerate(names[1:]):
        ax[1].bar(x+(i-.5)*.32,[-d['summaries'][name][sn]['peak_rpm_change_pct']['median'] for sn in scenes],.32,color=f'C{i+1}',label=f'Profile {i+1}')
    for a in ax:
        a.set_xticks(x,short,rotation=20,ha='right');a.legend();a.grid(axis='y',alpha=.2);a.set_axisbelow(True)
    ax[0].set_ylabel('Failed model trajectories / 255');ax[0].set_title('Deterministic stress scenarios')
    ax[1].set_ylabel('Median paired peak RPM reduction (%)');ax[1].set_title('Common successful models vs profile 0')
    fig.suptitle('Model screening only: not hardware improvement or failure probability')
    fig.savefig(HERE/'profiles.png',dpi=160);plt.close(fig)

if __name__=='__main__':main()
