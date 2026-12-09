"""Summarize auditable simulation and replay artifacts; never operate hardware."""
import hashlib,json
from pathlib import Path
import numpy as np
import verify as v

def med(rows,key):
    x=[r[key] for r in rows if r[key] is not None]
    return f'{np.median(x):.2f}' if x else '—'

def table(rows,names,scene):
    text=['|方案|停止/255|恢复/255|峰值rpm中位数|恢复秒中位数|',
          '|---|---:|---:|---:|---:|']
    for key,label in names:
        a=[r for r in rows if r['candidate']==key and r['scene']==scene]
        text.append(f"|{label}|{sum(r['trip_s']>=0 for r in a)}|{sum(r['recovery_s'] is not None for r in a)}|{med(a,'peak_rpm')}|{med(a,'recovery_s')}|")
    return '\n'.join(text)

def main():
    screen=v.read(v.OUT/'results.json');extra=v.read(v.OUT/'extra_results.json')
    nominal=v.read(v.OUT/'nominal_comparison.json')
    names=[('legacy','原慢参考'),('eq_v1','上一版平衡参考'),('eq2_x1','新版×1'),('eq2_x1.5','新版×1.5'),('eq2_x2','新版×2')]
    held=table(extra['rows'],names,'hold060')
    medium=table(extra['rows'],names,'medium_push')
    strong=table(extra['rows'],names,'strong_push')
    boundary=table(extra['rows'],names,'hold080')
    center=['|方案|峰值rpm|持载末3秒均值绝对值rpm|撤力恢复s|最大倾角°|',
            '|---|---:|---:|---:|---:|']
    for row in nominal:
        if row['scene']!='hold060':continue
        label=row['candidate'].replace('Previous reference','上一版平衡参考').replace('New reference, wheel x','新版×')
        center.append(f"|{label}|{row['peak_rpm']:.2f}|{row['held_abs_mean_rpm']:.2f}|{row['recovery_s']:.2f}|{row['peak_angle_deg']:.3f}|" if row['recovery_s'] is not None else f"|{label}|{row['peak_rpm']:.2f}|未完成持载|未恢复|停止前{row['peak_angle_deg']:.3f}|")
    noise=['|记录|滤波|30～70s内10s分段去趋势std °|短推估计变化中位/最大 °|',
           '|---|---|---:|---:|']
    for row in extra['replay']:
        label=Path(row['source']).name
        if label not in ['on_arrays.npz','impact_arrays.npz']:continue
        peaks=row.get('push_estimate_delta_deg')
        noise.append(f"|{label}|{row['order']}级 {row['fc']}Hz|{row['quiet_detrended10s_std_deg']:.6f}|"+(f'{np.median(peaks):.4f}/{max(peaks):.4f}' if peaks else '—')+'|')
    hashes={p:hashlib.sha256((v.ROOT/p).read_bytes()).hexdigest() for p in ['User/app_balance.c','User/config.h','tests/equilibrium_scenarios.c']}
    if hashes!=screen['source_hashes']:raise RuntimeError('Simulation results are stale relative to final kernel')
    text=f'''# 仅动量轮平衡参考重构与联合反馈筛选

2026-11-29。未连接设备、未烧录。工程与分析以用户要求的仅动量轮为范围，不接入前叉转向协同。
操作说明：[EQUILIBRIUM_REFERENCE.md](../../../User/EQUILIBRIUM_REFERENCE.md)。

## 决策

实现新版平衡参考v2，保留OFF/SHADOW/ON。首测候选为 `equilibrium=on + lqr.wheel_scale=1.5`；
倍率2作为偏重持载恢复的下一候选。默认仍OFF、倍率1，不在升级时自动改变已验证内环。
倍率3和5不开放给运行参数：3倍在强短推的255模型中92个停止；5倍初筛也出现额外失效。
这不是重新求解Riccati方程得到的新最优LQR，而是在已验证LQR172基础上的明确状态反馈变体。

## 为什么要重构

上一版估计连续运行，但参考与残差共同受APP_SLOW_MOTION和2秒quiet约束。
实际C内核中心模型复核：0.60名义N·m、0.25秒加载时，上一版加载后6.456秒触及3000rpm，
参考最大仅0.00886°；按该模型稳态需要约0.574°。原±0.5°范围也不足以覆盖该中心持载点。
因此本轮改变参考更新结构，同时扫描轮速反馈，而非仅调整慢积分。

## 已实现的控制结构

1. 对theta、q、absolute wheel rate使用一致的两级低通，以滤波状态导数计算beta。
2. 估计驱动的参考跟踪不等待quiet；仅残差校准仍需要quiet和运动/饱和等门控。
3. eta增加0.10/s的门控泄漏，限幅、总参考抗饱和和力矩方向抗饱和。
4. 不以绝对roll零点识别撤力；参考跟随beta+eta。坐标平移测试验证trim和测量同时平移时输出不变。
5. 有界参考变化用当前LQR原始力矩、theta/q/wheel/memory及方向性轮速余量约束。
6. 新增持久化参数lqr.wheel_scale，范围1～2；默认1，候选1.5及2明确由用户设置。

推荐参考参数：每级0.4Hz，ki=4.4e-6，范围±1°，变化率1.5°/s，残差范围±0.04°。
两级0.4Hz整体-3dB频率约0.257Hz；不要与旧单级0.4Hz混为一谈。
采用对称跟踪变化率，未照搬“朝绝对零点4°/s快释放”，避免把真实平衡零点变化当成撤力。

## 局部稳定性检查

按两级估计滤波、轮速低通、eta泄漏、LQR记忆和下一tick参考应用建立17状态离散线性模型。
仅在quiet已允许残差学习、所有范围/限速/力矩约束均未触发的邻域分析。
1、1.5、2倍均为255/255成员谱半径小于1；最差谱半径分别为0.99989168、0.99980731、0.99974026，
对应最慢衰减率约0.0542、0.0964、0.1299/s。详见local_stability.py与local_stability.json。
3倍甚至5倍在这个局部条件下也稳定，却在大短推中显著失败，说明局部稳定性不能代替饱和/门控场景检查。
因此这项结果只支持候选的小信号可行性，不构成实机全局鲁棒性保证。

方向性余量约束采用0.00835kg·m²、0.5秒预测长度的名义力矩近似，仅限制参考带来的增量，
不会强行跳参考来修复已有越界。它不是完整MPC/可恢复集证明，也不能保证下一tick状态变化不会造成饱和。
识别激励、行进参考源、首次种子时冻结参考应用；原保护保持有效。新控制没有使用实际转向角或操纵前叉。

## 验证方法

`tests/equilibrium_scenarios.c`调用生产`app_balance_update()`，不是另写Python控制器。
旧版使用本轮修改前保存的`app_balance_v1.c.snapshot`。新参数≤2的仿真使用当前生产内核；
3/5倍仅在research副本中扩大参数检查范围，不进入固件允许范围。
模型为既有255个确定性候选，输入、轮速缓存、LP8、LQR记忆、限幅、参考门控均包含在比较中。
机械模型2ms精确ZOH由矩阵指数离散，指数实现使用缩放/Taylor/平方，依赖numpy，不需要重装scipy。

这255个成员不是概率样本，不能把通过比例解释成实机成功率或置信区间。
部分初筛的5个代表索引可能指向同一极值成员；路线选择以下方完整255模型结果为依据。

场景包括：0.15缓加载、0.60快加载、慢加载快撤力、正反载荷、±0.2°测量偏置、±400rpm初始轮速、
0.80及1.30名义N·m短推，以及0.80持续载荷边界探查。
部分场景额外施加假设的高电流斜率下降和库仑摩擦，仅作敏感性场景，不称为已标定非线性模型。
未把G换算成真实重心高度，未假设转向几何。所有载荷为命令等效/名义量，不是已经测定的实机手推力矩。

恢复要求：撤力完成后，轮速≤100rpm、物理倾角≤0.05°、滤波角速度≤0.3°/s，并持续到记录末尾至少5秒。
停止条件：3000rpm或15°，达到后不再将清零状态计入正常统计。
持载指标只取撤力开始前最后3秒，不混入撤力或撤力后样本；未走完整保持期的组不用于持载收益结论。
恢复中位数只在已恢复成员中统计，必须与恢复数量一起阅读。

## 0.60持续加载：中心模型

0.25秒建立、保持12秒、0.15秒撤力。下列是理想测量、原线性等效对象上的闭环结果。

{chr(10).join(center)}

首测1.5倍相对仅重构参考的1倍：峰值约降低14.5%，恢复由8.24秒缩短为4.92秒。
它同时允许车辆充分倾靠持载平衡位置，所以不能用“旧方案停止前倾角较小”来评价旧方案更好。

![实际C内核仿真比较](nominal_comparison.png)

## 0.60持续加载：全部255模型

{held}

这是原线性等效对象，无需先认定7.8%磁饱和，也能重现旧门控失效和新版改善。
与独立评估报告的数量不同，是因为这里采用实际C内核、统一初态和本报告明确的对象/判据，不能混用两套计数。

## 短推代价

0.80名义N·m，0.025秒建立、0.225秒保持、0.025秒撤力：

{medium}

中心模型：上一版峰值453rpm、最大倾角0.382°、恢复3.87秒；新版1.5倍为479rpm、0.400°、2.65秒。
即恢复更快，但峰值轮速约增加5.7%，倾角约增加4.7%。2倍中心倾角0.459°，说明不能把倍率越大说成越好。

更强1.30名义N·m、相同时间程序：

{strong}

这不是已证明的实机冲击极限。选择1.5倍作为首测是为了减少持载/短推的冲突，2倍则偏向持载恢复。

## 明确未解决的边界

0.80名义N·m持续载荷，0.25秒建立、12秒保持、0.15秒撤力，并加入非线性敏感性假设：

{boundary}

新版仍有大量失败，不能宣称已经解决任意持续受力，更不能由这些候选失败推导“任何仅动量轮控制器都做不到”。
既有255模型未覆盖真实轮胎变化、所有初态、IMU安装误差、电机温升和全部电压限制。
当前仿真未执行完整CH040+姿态observer非线性链路；真实数据回放也不等于换控制器后的闭环验证。

## 历史数据的因果估计回放

来源为11月27日既有基线、8次短推、p21/p22的审计后npz；文件SHA256见extra_results.json。
输入直接使用已记录observer角、gyro和实际LQR使用的飞轮状态。缺帧不是控制器重置：≤20ms缺口分别以
“上一样本保持”和“到达样本保持”作敏感性重建；更大缺口重置，不把补算点当成实测数据。

{chr(10).join(noise)}

基线：新版0.4Hz两级的局部波动0.002358°，旧0.1Hz单级0.003297°，下降约28.5%。
但短推beta变化中位值由0.0939°增至0.1588°，最大由0.1304°增至0.2160°。
因此它改善了低频估计的速度/高频抑制组合，却更明显响应短推，必须同时检查闭环短推代价。
在上述基线和短推记录上，新0.4Hz两种缺口处理的最大差约0.00037°。
这些是估计波动与缺帧敏感性，不是对真实平衡角误差的置信区间。

## 工程交付

- OFF/SHADOW/ON同固件、独立候选状态、STOP事务；不增加运行中切换。
- 61字段配置v13，Flash v14：旧字段保留，旧equilibrium迁移OFF，轮速倍率1；备份槽迁移同样处理。
- 10Hz sidecar仍type13，元数据算法v2；新增残差保持、力矩约束、余量约束标志，兼容历史v1文件。
- 屏幕/电脑端倍率参数、实际系数遥测、解析器和系数审计均接通。
- 10个C套件/变体、77个Python测试通过；Debug、Release、balance-phase、balance-latency构建通过。
- Release静态链接RAM 127192B/128KiB（97.04%），Flash 192268B；未扩大采样队列。
- 未烧录，尚无新版持续受力实机数据，也未测新版硬件执行耗时。

## 下一步

用操作说明中的独立输出文件夹，先倍率1的SHADOW轻载对照，再新版1.5倍的180秒基线与同程序轻载保持。
优先记录加载/保持/撤力时刻、初始轮速、施力点及尽可能可重复的力。暂不重复p21/p22，不需要前叉协同。
确认基线与轻载后，再比较2倍。判断指标同时包含持载轮速及斜率、峰值倾角、限幅时间、撤力恢复，
不把持载轮速必须趋于零当作唯一目标。

源文件哈希在results.json中；完整场景、失败成员在results.json及extra_results.json，中心轨迹在nominal_comparison.npz。
复现入口为verify.py、validate_extra.py、plot_comparison.py及tests/run_equilibrium_tests.py。
'''
    (v.OUT/'REPORT.md').write_text(text,encoding='utf8')
    print('Report written; final kernel hashes match scenario results.')

if __name__=='__main__':main()
