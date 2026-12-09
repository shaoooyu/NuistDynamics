"""Summarize the held-out E trial and frozen-model frequency tradeoff."""
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from analyze_e import BASE, OUT, joint, ref


def main():
    d=json.loads((OUT/'comparison.json').read_text())
    records={k:json.loads((BASE.parent/f'2026-11-6_{k}_p21/analysis/phase/phase_blocks_summary.json').read_text())[0] for k in ['E','F']}
    modelpath=BASE.parent/'2026-11-6_070_identification/analysis/two_frequency_models.npz'
    models=np.load(modelpath)
    configs={k:joint.cfg(k,low=low,fc=fc) for k,low,fc in [('E',15.5,1.5),('F',14,2.5)]}
    f=np.unique(np.r_[np.geomspace(.1,3,400),[.1,.2,.35,.55,.7,1.,1.5,2.,3.]])
    responses={k:joint.prior.response(models['members'],f,c) for k,c in configs.items()}
    ratio=abs(responses['E']['external_q']/responses['F']['external_q'])
    # Same K/W and plant: controller-change ratio also applies to an external
    # disturbance channel, although its absolute transfer differs from injection.
    assert np.allclose(ratio,abs(responses['E']['q']/responses['F']['q']))
    envelope=np.quantile(ratio,[0,.5,1],axis=0)
    modes={}
    for k,c in configs.items():
        roots=joint.prior.poles(models['center'],c)[0]
        oscillatory=max((z for z in roots if .15<z.imag/(2*np.pi)<1.5),key=lambda z:z.real)
        modes[k]=dict(slowest_decay_per_s=float(-max(roots.real)),oscillatory_real=float(oscillatory.real),
            oscillatory_imag=float(oscillatory.imag),frequency_hz=float(oscillatory.imag/(2*np.pi)),zeta=float(-oscillatory.real/abs(oscillatory)))
    theory=dict(frequencies_hz=f.tolist(),ratio_min_median_max=envelope.tolist(),center_modes=modes,
        assumptions='Frozen two-frequency command-equivalent model family. Linear identical plant, K/W unchanged. Pole calculation uses continuous filter prototypes and Pade(1,1) for 2ms delay. No new measured frequency; envelope is not a confidence interval.')
    (OUT/'frequency_tradeoff.json').write_text(json.dumps(theory,indent=2),encoding='utf-8')
    fig,ax=plt.subplots(figsize=(9,4.8),layout='constrained')
    ax.fill_between(f,100*(envelope[0]-1),100*(envelope[2]-1),alpha=.2,label='32 frozen models: min-max')
    ax.semilogx(f,100*(envelope[1]-1),label='Model median')
    ax.axhline(0,color='gray',lw=1)
    ax.scatter([.55],[100*(d['comparison']['rate_rad_s']['E_over_F']['gain']-1)],color='black',zorder=3,label='Measured motor injection at 0.55 Hz')
    ax.set(xlabel='Frequency (Hz)',ylabel='E/F response change (%)',title='E improves 0.55 Hz; the frozen models predict a cost near 1 Hz',xlim=(.1,3))
    ax.grid(alpha=.25);ax.legend();fig.savefig(OUT/'frequency_tradeoff.png',dpi=160);plt.close(fig)
    p=d['prediction'];e=d['details']['E'];er=records['E'];ep=ref.part(er,'rate_rad_s')
    lines=['# E profile 21 分析 — 2026-11-06','',
        '**结果：E 在 0.55 Hz 的改善符合事先预测；继续保留 F 为抗冲击实验候选，暂不把 E 升为默认参数。**', '',
        '本次新增文件实际位于 `2026-11-6_E_p21`，用户提及的 F 目录为已有对照。用户确认本次 Enter 后全程未碰车，机械、电机、IMU 配置未变，无明显异常。', '',
        '本轮验证了模型预测控制器变化的能力，也把下一阶段问题收敛到外部短推/恢复过程。无需为这个结论继续重复 profile21/22 或加大激励。', '',
        '## 1. 数据与执行核对', '',
        f"- E 配置：K100、W=0.0036414、Rhigh8、Rlow15.5、fc1.5 Hz、LP8、动态 ON。",
        f"- 完整执行 profile21 的 348 s，6/18 mN·m、正反相位各段正确。接收 {e['quality']['received_samples']:,} 样本，缺失 {e['quality']['unavailable_transmitted']} 个，占 {100*e['loss_fraction']:.5f}%；最大接收样本间隔 {e['max_gap_ms']:.0f} ms。",
        '- BEGIN/元数据/正常 END 完整；BIN 回放与 CSV 一致，配置侧文件一致。88 个 CRC 错误已剔除，MCU 丢样/控制超时/语义错误为零。',
        f"- 注入波形最大误差 {er['waveform_max_error_nm']:.3g} 名义 Nm，requested/applied 一致；总命令叠加及动态/滤波递推通过。参考和命令限幅次数为零。",
        f"- 激励运行阶段最大轮速 {e['wheel_peak_rpm']:.1f} rpm、最大总命令 {e['command_peak_nm']:.5f} 名义 Nm、最大控制工作时间 {e['work_max_us']:.2f} μs。", '',
        '## 2. 固定输入下，E 的改善确实存在', '',
        '主比较使用 18 mN·m 段，舍弃每段前 20 s 过渡及末尾斜坡。四个稳态窗为 122～142、142～162、204～224、224～244 s。使用真实 tick 拟合复数频响，不插值缺样。表中峰值均为 0.55 Hz 目标分量，不是原始波形最大值。', '',
        '| 通道 | C | F | E | E/F 变化 |', '|---|---:|---:|---:|---:|']
    for ch,label in [('rate_rad_s','角速度 °/s'),('roll_rad','roll °'),('wheel_rpm','轮速 rpm'),('torque_cmd_nm','总命令 名义 Nm'),('iq_ma','测量 Iq A')]:
        x=d['comparison'][ch]
        lines.append(f"| {label} | {x['peaks']['C']:.6f} | {x['peaks']['F']:.6f} | {x['peaks']['E']:.6f} | {100*(x['E_over_F']['gain']-1):+.2f}% |")
    lines += ['', '角速度相对 C 合计降低 27.95%，相对 F 降低 12.27%；正反相位分别支持降低 15.13%、9.44%。'
        '各删去一个 E/F 稳态窗，降低范围为 10.07%～15.39%；所有单窗交叉配对的降低范围为 2.76%～18.63%。这是窗口敏感性范围，不是多次独立实车重复的置信区间。', '',
        f"E 四窗复数离散度 {100*ep['relative_period_scatter']:.2f}%，正反相位复数差异 {100*ep['phase_group_difference_relative']:.2f}%；F 对应为 1.52%、1.06%。E 的四窗目标峰值分别为 "+'、'.join(f'{x:.5f}' for x in ep['period_output_peak'])+' °/s。较大的第三窗保留，不以偏离平均为由删掉。', '',
        '目标响应相对邻近未激励频点的幅值 RMS 比为 16.5～31.2，18 mN·m 足以辨识。6 mN·m 段离散度约 104%，不用于精确排名或推断幅值非线性；不能把两幅值归一化增益差直接解释为非线性。', '',
        '18 mN·m 稳态平均轮速 E=184.8、F=209.2 rpm；并非完全相同。下面对象反推检验用于检查本频点是否随工作点明显变化。', '',
        '## 3. 冻结预测检验：幅值和相位均吻合', '',
        '保持对象、K、W 不变，仅改变角速度反馈 Cq，事先公式为：', '',
        '```', 'Hq,E = Hq,F / [1 − (Cq,E − Cq,F) Hq,F]',
        'Cq = LP8 × [Rhigh + (Rlow − Rhigh) LPfc]', '```', '',
        '| 项目 | 事先预测 | E 实测 |', '|---|---:|---:|',
        f"| 角速度增益 (°/s)/名义 Nm | {p['F_based']['gain']:.5f} | {p['observed']['gain']:.5f} |",
        f"| 相位 | {p['F_based']['phase_deg']:.3f}° | {p['observed']['phase_deg']:.3f}° |",
        f"| 18 mN·m 目标峰值 | {p['predicted_peak_deg_s']:.6f}°/s | {d['comparison']['rate_rad_s']['peaks']['E']:.6f}°/s |", '',
        f"实测/预测幅值误差 {100*p['observed_over_predicted_gain_error']:+.2f}%，相位误差 {p['phase_error_deg']:+.3f}°，复数相对误差 {100*p['complex_error']:.2f}%。预测误差使用 |实测/预测−1|；冻结模型误差沿用之前 |模型/实测−1| 的定义。", '',
        '主平均值通过事先 ±5% 幅值尺度；四个单窗为 −7.05%、−4.19%、+7.19%、−3.85%，有两窗超出 ±5%。逐个删一窗的平均预测误差为 −5.07%～−0.30%。因此结论是“平均预测准确、单窗散布约7%”，不能写成任何时段都在5%以内。', '',
        f"此前冻结中心模型的角速度复数误差为 {100*p['frozen_center_complex_error']:.2f}%。32 个两频点候选模型预测 q、roll、轮速、总命令四通道，{p['frozen_models_pass_counts']['0.05']} 个最大误差≤5%，全部32个≤10%；全体最大误差 {100*p['frozen_models_four_channel_max_error'][-1]:.2f}%。", '',
        '本次没有用 E 重新拟合再验证。32 个是同一批辨识数据构成的模型情景，不是32次独立测试；全部通过10%尺度意味着本轮验证了已有范围，不能据此再声称大幅缩窄参数区间。', '',
        '反推对象 Pq=Hqd/Hud，E/F 幅值差 +0.310%、相位差 +0.172°。E 的 A055=Ge+11.9422Je 为104.316，逐窗103.721～105.007；Tq平均约10.05 ms，逐窗4.91～17.05 ms；Jwe约0.008536、Tw约20.23 ms。'
        'A较稳定，滞后逐窗散布较大；这不足以推翻此前模型，也不应只取平均滞后来宣称精确标定。', '',
        '所有对象参数仍是命令等效量。未重标电机力矩，未测真实重心，不把 Ge/(15.8×9.7949) 当作重心高度。', '',
        '## 4. 理论上，为什么单频更好不保证短推更好', '',
        '在固定线性对象且 K/W 不变时，同一外部扰动到 q 的 E/F 比值，也等于上述闭环分母比。'
        '因此电机注入试验对“同一频率的反馈改进”具有实际外扰意义；但外扰的绝对传递函数与电机注入不同，短推还覆盖多个频率和状态。', '',
        '冻结模型给出以下 E/F 幅值比，未用本次结果调参：', '',
        '| 频率 | 32模型预测 E/F 范围 | 解释 |', '|---|---|---|']
    for freq in [.1,.35,.55,.7,1.,1.5]:
        i=int(np.flatnonzero(f==freq)[0]);lo,_,hi=envelope[:,i]
        lines.append(f"| {freq:g} Hz | {lo:.4f}～{hi:.4f} | E 相对 F 变化 {100*(lo-1):+.1f}%～{100*(hi-1):+.1f}% |")
    lines += ['', '**模型本身就预测 E 在约1 Hz 会比 F 放大8.1%～9.2%。**0.55 Hz 改善不是全频段改善；1 Hz 的数值目前是模型外推，尚未被新的1 Hz实测验证，不能拿它直接解释手推尾段恶化的全部幅度。', '',
        '中心模型的振荡极点：F约−1.376±j3.232，E约−1.798±j3.529；最慢衰减率分别约0.658、0.685 s⁻¹。'
        '这是连续滤波原型及2 ms延迟的一阶Padé近似。E的模型极点没有简单变慢，因此不能编造“增大阻尼必然拖慢恢复”的解释。'
        '恢复还取决于模态权重、外力形状/离手状态、工作点和未建模自主运动。低频模型也未包含高频共振，以上不构成实机全频稳定裕度。', '',
        '结合上一轮手推，最匹配 E3/F3 的回摆增加14.6%～28.5%、恢复延长22.9%～55.9%（零点敏感性）。'
        '本次单频验证不覆盖那项结果，也不能证明手推差异完全是力度不同。当前边界已清楚：模型对这一频点及控制器变化有效，短推恢复排名尚不足以由它单独决定。', '',
        '## 5. 高频与无输入自主运动', '',
        '连续样本分段频谱，缺tick处分开，512/1024点Hann窗、50%重叠。20～30 Hz 角速度RMS的 E/F 变化：', '',
        '| 区段 | 512点 | 1024点 |', '|---|---:|---:|',
        '| 无注入背景 | −0.78% | −7.78% |', '| 18 mN·m稳态 | −9.11% | −9.19% |', '',
        '高幅稳态20～200 Hz总角速度RMS变化仅+0.53%～+0.73%，20～30 Hz命令RMS降低5.1%～5.8%，电流RMS降低1.0%～1.8%。'
        '同为150～250 rpm的非重叠窗比较，角速度降低7.84%，命令降低5.16%，电流基本不变。高幅稳态没有显示高频代价上升。', '',
        '无注入背景仍受瞬态及窗口权重影响：改为1024点非重叠窗，角速度变化为+14.53%；逐个去掉一个背景块为+5.42%～+18.18%。'
        '而只比较LP8角速度RMS≤0.1°/s、轮速150～250 rpm的窗口，两组各19窗，角速度变化−0.20%、命令−1.23%、电流+2.39%。'
        '因此背景算法/窗口敏感性包络为约−7.8%～+18.2%；不把某个口径写成E固定改善或恶化高频。', '',
        '无注入0.15～3 Hz角速度RMS由F的0.11591降到E的0.11067°/s，仅降低4.5%；高幅稳态非目标低频RMS由0.01606到0.01617°/s，基本不变。'
        '这说明主要收益集中在受迫目标响应，尚未消除自主运动或恢复尾段问题。', '',
        '## 6. 下一步与参数决策', '',
        '1. 保留 F（K100、W0.0036414、Rhigh8、Rlow14、fc2.5、LP8、动态ON）作下一阶段抗冲击候选；C仍是此前工作基线。E保留为窄频抗扰候选，不升为比赛默认。',
        '2. 暂停重复profile21/22，不增幅、不继续增加Rlow。现有18 mN·m已完成此次模型检验。',
        '3. 下一阶段优先减少外部输入的不确定性：用软接触摆锤固定摆长、释放高度和车身接触位置，记录释放/接触过程，按相同初始轮速范围分组。固定释放能量不等于相同传递冲量，需保留碰撞/离手状态记录。没有装置时现有手推仍可作探索，但不再据它报告精确的控制器收益百分比。',
        '4. 先把可重复外扰在 F 上跑通，再比较C/F的回摆、2～6 s尾段和恢复时间；不预先开新一轮大范围扫参。初始响应控制在既有较小短推约0.2～0.3°的范围，暂不超过此前已测范围。具体摆锤质量/高度应由装置和实测响应确定，不能用未知重心或等效惯量冒充物理计算。', '',
        '若当前仍为E，停车、关闭采集后恢复F：', '', '```powershell',
        'python tools/bike.py set K=100 W=0.0036414 Rhigh=8 Rlow=14 fc=2.5 lp=8 mode=on', '```', '',
        '本轮仅新增离线分析和报告，未打开串口、改实时参数或固件。', '',
        '## 文件', '',
        '- [实测与预测、高频对比](comparison.png)',
        '- [模型频率取舍](frequency_tradeoff.png)',
        '- [完整结果](comparison.json)、[模型频率包络](frequency_tradeoff.json)',
        '- [上一轮E/F短推报告](../../2026-11-6_EF_impact/analysis/report_20261106.md)', '',
        '复现：先运行 tools/analyze_phase_blocks.py（本次CSV，输出analysis/phase），然后本目录 analyze_e.py、write_report.py。所有原始记录、配置及冻结模型哈希均已复核，未改写。','']
    for path,digest in d['source_sha256'].items():
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest,path
    (OUT/'report_20261106.md').write_text('\n'.join(lines),encoding='utf-8')
    print('Report and frequency tradeoff written; all raw/model/summary hashes unchanged.')


if __name__=='__main__':main()
