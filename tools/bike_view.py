"""Console presentation only; no serial access or parameter writes."""
import math

GROUPS = {
    'speed': '轮速环', 'angle': '倾角环', 'rate': '角速度环',
    'reference': '直立点与保护', 'dynamic': '动态反馈', 'filter': '角速度滤波',
    'slow': '慢参考', 'observer': '姿态观测器',
    'momentum': '飞轮余量与参考协调',
    'lqr': '状态反馈：原172／联合J1',
    'equilibrium': '受力平衡位置与参考',
    'fast': '快速扰动补偿',
}
DESCRIPTIONS = {
    'lqr.feedback_profile': ('实际反馈档：0原反馈、1联合候选J1、2重新设计RF2、3 D116收缩50%', '0/1/2/3'),
    'lqr.response_scale': ('输出记忆响应倍率；快补偿按实际倍率归一化', 'x'),
    'fast.profile': ('快补偿参数档：0原档、1提高带宽、2提高带宽与增益、3适度超前补偿', '0/1/2/3'),
    'equilibrium.cutoff_hz': ('平衡位置估计带宽', 'Hz'),
    'equilibrium.ki': ('轮速残差积分', '1'),
    'equilibrium.limit_deg': ('候选参考范围', 'deg'),
    'equilibrium.slew_deg_s': ('候选参考变化率上限', 'deg/s'),
    'equilibrium.residual_limit_deg': ('残差积分范围', 'deg'),
    'lqr.wheel_scale': ('LQR 轮速反馈倍率', 'x'),
    'reference.trim_deg': ('直立点偏置', 'deg'),
    'limit.roll_ref_rad': ('总倾角参考限幅', 'rad'),
    'limit.wheel_rpm': ('飞轮超速门限', 'rpm'),
    'dynamic.k': ('动态倾角系数 K', 'Nm/rad'),
    'dynamic.w': ('轮速反馈系数 W', 'Nm/(rad/s)'),
    'dynamic.rate_high': ('高频角速度系数', 'Nm/(rad/s)'),
    'dynamic.rate_low': ('低频角速度系数', 'Nm/(rad/s)'),
    'dynamic.cutoff_hz': ('动态支路转折频率', 'Hz'),
    'filter.rate.cutoff_hz': ('角速度低通截止频率；LQR范围4–12，已测基线8', 'Hz'),
    'slow.ki': ('慢参考积分系数', '1'),
    'slow.cutoff_hz': ('轮速低通截止频率', 'Hz'),
    'slow.limit_deg': ('慢参考范围', 'deg'),
    'slow.slew_deg_s': ('慢参考变化率上限', 'deg/s'),
    'slow.rate_gate_deg_s': ('安静角速度门限', 'deg/s'),
    'slow.angle_gate_deg': ('安静倾角门限', 'deg'),
    'slow.quiet_ms': ('安静保持时间', 'ms'),
    'momentum.start_fraction': ('开始协调的转速占比', '相对超速门限'),
    'momentum.full_fraction': ('达到最大协调的转速占比', '相对超速门限'),
    'momentum.gain_max': ('慢参考最大倍率', '1'),
    'momentum.slew_max_deg_s': ('协调变化率上限', 'deg/s'),
    'observer.cutoff_hz': ('观测器新角度校正系数；有效速度取决于更新率', 'Hz'),
    'observer.limit_deg': ('观测器校正限幅', 'deg'),
    'observer.slew_deg_s': ('观测器校正变化率上限', 'deg/s'),
    'observer.bias_ki': ('角速度偏置积分系数', '1'),
    'observer.bias_limit_deg_s': ('角速度偏置限幅', 'deg/s'),
    'observer.motion_gate_deg_s': ('运动门限', 'deg/s'),
    'observer.quiet_ms': ('安静保持时间', 'ms'),
}
LIMITS = {'speed': 'limit.speed_trim_rad', 'angle': 'limit.rate_ref_rad_s', 'rate': 'limit.torque_nm'}
for loop, unit in (('speed', 'rad'), ('angle', 'rad/s'), ('rate', 'Nm')):
    for term, label, term_unit in (
        ('kp', '比例增益 Kp', 'SI'), ('ki', '积分增益 Ki', 'SI/s'),
        ('kd', '微分增益 Kd', 'SI*s'), ('integral_limit', '积分输出限幅', unit),
        ('d_cutoff_hz', '微分低通截止频率', 'Hz'), ('terms', '启用项位掩码 P=1 I=2 D=4', 'bits'),
    ):
        DESCRIPTIONS[f'pid.{loop}.{term}'] = (label, term_unit)
    DESCRIPTIONS[LIMITS[loop]] = ('环路输出限幅', unit)
for name in ('dynamic.mode', 'filter.rate.mode', 'slow.mode', 'observer.mode', 'momentum.mode', 'lqr.mode', 'equilibrium.mode', 'fast.mode', 'equilibrium.moving_mode'):
    DESCRIPTIONS[name] = ('工作模式', 'off/shadow/on')


def group_for(name):
    for loop, limit in LIMITS.items():
        if name.startswith(f'pid.{loop}.') or name == limit:
            return loop
    return name.split('.')[0] if name.split('.')[0] in GROUPS else 'reference'


def format_value(name, value):
    if name.endswith('.mode'):
        return {0: 'off（关闭）', 1: 'shadow（仅计算）', 2: 'on（启用）'}.get(value, str(value))
    return f'{value:.9g}'


def field_role(name, values):
    """Describe the selected output path, not merely each stored mode flag."""
    if values is None:
        return ''
    lqr = values.get('lqr.mode') == 2
    if name in ('limit.torque_nm', 'limit.roll_ref_rad', 'limit.wheel_rpm', 'reference.trim_deg'):
        return '实际控制共用'
    if lqr and (name.startswith(('pid.', 'dynamic.')) or name in ('limit.speed_trim_rad', 'limit.rate_ref_rad_s')):
        return '旧控制器比较，不决定 LQR 输出'
    if values.get('equilibrium.mode') == 2 and name in ('slow.ki', 'slow.limit_deg', 'slow.slew_deg_s'):
        return '当前由 equilibrium 接管，不生效'
    if name == 'equilibrium.ki':
        return '静止残差积分；行进 KI 由固件单独定义'
    if name == 'equilibrium.slew_deg_s':
        return '静止参考上限；行进另有限速'
    if name.startswith('momentum.') and values.get('momentum.mode') != 2:
        return '余量监测，不协调实际参考'
    return ''


def display_fields(fields, aliases, *, values=None, group=None):
    if values is not None:
        controller = 'LQR' if values.get('lqr.mode') == 2 else 'dynamic' if values.get('dynamic.mode') == 2 else 'PID'
        print(f'实际输出控制器：{controller}；参数旁注明当前用途。')
    for key, title in GROUPS.items():
        names = [name for name in fields if group_for(name) == key]
        if not names or group not in (None, key):
            continue
        print(f'\n[{title} / {key}]')
        for name in names:
            label, unit = DESCRIPTIONS.get(name, (name, ''))
            short = next((a for a, target in aliases.items() if target == name), '')
            shown = f' = {format_value(name, values[name])}' if values is not None else ''
            role = field_role(name, values)
            print(f'  {name}{shown}  | {label} [{unit}]' + (f'  短名: {short}' if short else '') + (f'  用途: {role}' if role else ''))


def capture_help(moving, baseline, ground=False):
    lines = ['采集中输入命令并回车：', '  status    查看本地最新采集状态',
             '  h / help  显示操作帮助', '  q         结束采集并排空缓存；不停止平衡或后轮']
    if not baseline:
        lines += ['  s / Enter 请求开始辨识激励（先使车辆稳定平衡）', '  a         取消激励；继续采集和平衡']
    if ground:
        lines += ['  g                    手动启动一次定时起停']
    elif moving:
        lines += ['  rear speed 20 [毫秒]  设置后轮目标转速；省略时长为持续运行',
                  '  rear speed 0         保持速度环开启，目标为零']
    if moving:
        lines += ['  rear status          查询后轮实际状态',
                  '  rear diag            查询首次停止诊断',
                  '  rear stop            关闭后轮输出',
                  '  m 标签               添加实验标记']
    return '\n'.join(lines)


def display_progress(status):
    stages = {'preparing': '准备中', 'recording': '记录中', 'draining': '排空中', 'ended': '已收尾'}
    sample = status.get('sample') or {}
    mode = {0: 'STOP', 1: 'ARMING', 2: 'BALANCE', 3: 'FAULT', 4: 'PREPARING'}.get(sample.get('mode'), '未知')
    age = status.get('sample_age_s')
    freshness = '尚无样本' if age is None else f'最近样本 {age:.1f}s 前'
    print(f"[{stages[status['stage']]}] {status['elapsed_s']:.0f}/{status['limit_s']:g}s"
          f" | 车辆={mode}（{freshness}） | 样本={status['samples']}"
          f" | 缺失tick={status['tick_gaps']} | CRC错误={status['crc_errors']}")
    numbers = []
    for name, title, unit, scale in (
        ('roll_rad', 'IMU倾角', 'deg', 180/math.pi),
        ('rate_rad_s', '原始角速度', 'deg/s', 180/math.pi),
        ('wheel_rpm', '飞轮', 'rpm', 1),
    ):
        value = sample.get(name)
        if value is not None and math.isfinite(value):
            numbers.append(f'{title}={value*scale:.3f} {unit}')
    if numbers:
        print('  ' + ' | '.join(numbers))
    equilibrium=status.get('equilibrium')
    if equilibrium:
        age=status.get('equilibrium_age_s')
        if age is None or age>1 or not equilibrium['flags']&1:
            print('  平衡位置：当前无有效新样本')
        else:
            flags=equilibrium['flags'];mode='on' if flags&4 else 'shadow'
            reasons=[name for bit,name in ((32,'辨识'),(64,'运动'),(128,'饱和'),(256,'等待'),(2048,'行进源'),
                (16384,'残差学习暂停'),(32768,'力矩约束'),(65536,'轮速余量约束')) if flags&bit]
            print(f"  平衡位置={math.degrees(equilibrium['beta_rad']):+.4f} deg | {mode}"
                  f" | 候选/实际偏移={math.degrees(equilibrium['candidate_rad']):+.4f}/"
                  f"{math.degrees(equilibrium['applied_rad']):+.4f} deg"
                  f" | 跟踪={'更新' if flags&16 else '保持'} | 状态={','.join(reasons) or '正常'}")
    fast=status.get('fast')
    if fast:
        age=status.get('fast_age_s')
        if age is None or age>1 or not fast['flags']&1:
            print('  快补偿/行进交接：当前无有效新样本')
        else:
            flags=fast['flags'];mode='on' if flags&4 else 'shadow' if flags&2 else 'off'
            source='两圈均值' if not flags&2048 else '连续低通'
            state='on' if flags&1024 else 'shadow' if flags&512 else '静止/关闭'
            print(f"  快补偿={mode} | 候选/实际={fast['candidate_nm']:+.4f}/{fast['applied_nm']:+.4f} Nm"
                  f" | 混合={fast['blend']:.2f} | 行进参考={state}/{source}"
                  f" | 更新={'允许' if flags&256 else '暂停'}")
    reserve = status.get('momentum')
    if reserve:
        age = status.get('momentum_age_s')
        if age is None or age > 1 or not reserve['flags'] & 1:
            print('  飞轮余量：当前无有效新样本')
        else:
            flags = reserve['flags']
            state = 'on' if flags & 8 else 'shadow' if flags & 4 else 'off（仅监测）'
            horizon = reserve['outward_horizon_s']
            estimate = f'{horizon:.1f}s' if math.isfinite(horizon) else '无有效外漂趋势'
            print(f"  余量 +方向={reserve['positive_margin_rpm']:.0f} / -方向={reserve['negative_margin_rpm']:.0f} rpm"
                  f" | 漂移={reserve['trend_rpm_s']:+.1f} rpm/s | 按当前趋势到门限≈{estimate}")
            print(f"  参考协调={state} | 倍率={reserve['gain']:.2f}"
                  f" | 候选/实际={math.degrees(reserve['candidate_rate_rad_s']):+.4f}/"
                  f"{math.degrees(reserve['applied_rate_rad_s']):+.4f} deg/s"
                  f" | 门控={'暂停' if flags & 64 else '允许'} | 限幅={'是' if flags & 128 else '否'}")


def display_quality(quality):
    outcome = '完整无损' if quality.get('complete_without_loss') else '存在缺失或未完整收尾'
    print(f"采集结果：{outcome}；有效样本 {quality.get('received_samples', 0)}；"
          f"正常结束={'是' if quality.get('normal_end') else '否'}；"
          f"CRC错误 {quality.get('crc_errors', 0)}")
    print('详细质量与缺失统计见同名 .quality.json。')


def announce_capture(message):
    # Keep firmware replies verbatim for diagnosis; explain the main milestones.
    if message.startswith('Recording ready:'):
        print('[采集就绪 / Recording ready] 回执、数据头和配置已核对，可按车辆原方式启动平衡。')
    elif message.startswith('Time limit:'):
        print('[到达时限] 正在取消激励并排空采集缓存；平衡和后轮继续运行。')
    elif message.startswith('Cancelling injection and draining'):
        print('[结束采集] 正在取消激励并排空缓存；平衡和后轮继续运行。')
    else:
        print(message)
