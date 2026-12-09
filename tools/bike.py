"""STOP-only parameter transactions and recording; no analysis or automatic motor start."""
import argparse
from contextlib import ExitStack
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import re
import struct
import sys
import threading
import time
import uuid
import shutil
import difflib

from config_contract import ConfigMetadata, FIELDS, field_scale
from debug_binary import WireDecoder
from bike_view import (GROUPS, DESCRIPTIONS, display_fields, format_value, field_role,
                       capture_help, display_progress, display_quality, announce_capture)

ROOT = Path(__file__).resolve().parents[1]
ALIASES = {
    'k': 'dynamic.k', 'w': 'dynamic.w',
    'rhigh': 'dynamic.rate_high', 'rlow': 'dynamic.rate_low',
    'fc': 'dynamic.cutoff_hz', 'lp': 'filter.rate.cutoff_hz',
    'mode': 'dynamic.mode', 'filter': 'filter.rate.mode', 'observer': 'observer.mode',
    'speedp': 'pid.speed.kp', 'anglep': 'pid.angle.kp', 'ratep': 'pid.rate.kp',
    'trim': 'reference.trim_deg',
    'slow': 'slow.mode',
    'momentum': 'momentum.mode',
    'lqr': 'lqr.mode', 'equilibrium': 'equilibrium.mode', 'eq': 'equilibrium.mode', 'fast': 'fast.mode',
}
MODES = {'off': 0, 'shadow': 1, 'on': 2}
MODE_FIELDS = ('dynamic.mode', 'filter.rate.mode', 'slow.mode', 'observer.mode', 'momentum.mode', 'lqr.mode', 'equilibrium.mode', 'fast.mode', 'equilibrium.moving_mode')


def assignments(items, current=None, *, resolve=True):
    result = {}
    for item in items:
        if item.count('=') != 1:
            raise ValueError(f'参数格式应为 名称=值：{item}')
        name, value = (part.strip().lower() for part in item.split('='))
        name = ALIASES.get(name, name)
        if name not in FIELDS:
            suggestions = difflib.get_close_matches(name, [*ALIASES, *FIELDS], n=3)
            hint = '；可能是：' + '、'.join(suggestions) if suggestions else ''
            raise ValueError(f'未知参数：{name}{hint}。用 fields 查看名称、短名和单位。')
        if name in result:
            raise ValueError(f'重复参数：{name}')
        if name in MODE_FIELDS and value.lower() in MODES:
            number = MODES[value.lower()]
        else:
            number = float(value)
        if not math.isfinite(number):
            raise ValueError(f'参数必须为有限数：{name}')
        if name in MODE_FIELDS and number not in MODES.values():
            raise ValueError(f'{name} 应为 off/shadow/on 或 0/1/2')
        if name=='lqr.feedback_profile' and number not in (0,1,2,3):
            raise ValueError('lqr.feedback_profile 应为 0（原反馈）、1（J1）、2（RF2）或 3（D116收缩50%）')
        if name=='fast.profile' and number not in (0,1,2,3):
            raise ValueError('fast.profile 应为 0（原档）、1（提高带宽）、2（提高带宽与增益）、3（适度超前补偿）')
        result[name] = float(number)
    if not resolve:
        return result
    # Coordination ON uses the existing slow ON state; never auto-enable a
    # previously disabled controller. Firmware verifies the full configuration.
    if result.get('momentum.mode') == 2 and result.get('slow.mode', 2) != 2:
        raise ValueError('momentum=on 要求 slow=on')
    if result.get('equilibrium.mode') in (1,2):
        if result.get('lqr.mode',2)!=2 or result.get('slow.mode',2)!=2:
            raise ValueError('equilibrium 要求 lqr=on、slow=on；不会自动切换控制器')
        if result['equilibrium.mode']==2 and result.get('momentum.mode')==2:
            raise ValueError('equilibrium=on 请同时指定 momentum=shadow 或 off')
    # Enabling dynamic requires the actual feedback filter. Preserve its cutoff.
    if result.get('dynamic.mode') in (1, 2):
        if 'filter.rate.mode' in result and result['filter.rate.mode'] != 2:
            raise ValueError('动态 shadow/on 要求 filter=on')
        result['filter.rate.mode'] = 2.0
    if result.get('slow.mode') in (1,2):
        lqr_on = result.get('lqr.mode', (current or {}).get('lqr.mode')) == 2
        if (not lqr_on and 'dynamic.mode' in result and result['dynamic.mode']!=2) or ('filter.rate.mode' in result and result['filter.rate.mode']!=2):
            raise ValueError('慢参考要求 lqr=on 或 dynamic=on，并且 filter=on')
        if not lqr_on:
            result['dynamic.mode']=2.0
        result['filter.rate.mode']=2.0
    return result


def stamp():
    return datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')


def unique_path(folder, label, suffix):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    return folder / f'{stamp()}_{label}_{uuid.uuid4().hex[:6]}{suffix}'


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as out:
        json.dump(data, out, ensure_ascii=False, indent=2, allow_nan=False)
        out.write('\n')


def export_config(path, config):
    write_json(path, {'format': 'nuist-config-v1',
                      'created_at': datetime.now().astimezone().isoformat(),
                      'metadata': config.metadata_lines})


def load_config(path):
    data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if data.get('format') != 'nuist-config-v1' or not isinstance(data.get('metadata'), list):
        raise ValueError('不是 bike.py save 导出的完整配置文件')
    config = ConfigMetadata()
    for line in data['metadata']:
        config.feed(line)
    if not config.header or not config.complete():
        raise ValueError('配置文件缺字段')
    config.metadata_lines = data['metadata']
    return config


class Console:
    """One reader, one outstanding request, no retries of mutations."""
    def __init__(self, port, clock=time.monotonic):
        self.port = port
        self.clock = clock
        self.decoder = WireDecoder(text_prefixes=(b'#', b'SPEEDTRACE_', b'OK SPEEDTRACE '))
        self.request = 7000

    def command(self, command, *, multi=False, timeout=10, on_line=None):
        self.request += 1
        request = self.request
        self.port.write(f'@{request} {command}\n'.encode('ascii'))
        deadline = self.clock() + timeout
        lines, reply, done = [], {}, False
        while self.clock() < deadline:
            for kind, payload in self.decoder.feed(self.port.read(4096)):
                if kind != 0:
                    raise ValueError('已有采集流，请在原采集窗口按 q 并等排空结束后重试')
                line = payload.decode('ascii', errors='replace' if on_line else 'strict').strip()
                if on_line is None:
                    lines.append(line)
                else:
                    on_line(line.encode('ascii', 'backslashreplace').decode('ascii'))
                if line.startswith(f'# R id={request} '):
                    fields = dict(t.split('=', 1) for t in line.split() if '=' in t)
                    if fields.get('result') == 'error':
                        raise ValueError(f'主控拒绝 {command}：{line}')
                    if fields.get('result') == 'ok':
                        reply = fields
                    done = fields.get('result') == ('end' if multi else 'ok')
            if done:
                return lines, reply
        raise TimeoutError(f'{command} 回复超时；不自动重试写操作，请重新 show 核对实际配置')

    def snapshot(self):
        self.readback_failures = []
        for attempt in range(3):
            # Retry only a completed READ with invalid metadata. Never replay
            # begin/set/apply or hide a command rejection/timeout.
            lines, reply = self.command('param show', multi=True)
            try:
                config = ConfigMetadata()
                config.metadata_lines = [s for s in lines if s.startswith(('# config ', '# cfg '))]
                for line in config.metadata_lines:
                    config.feed(line)
                if not config.header or not config.complete() or not reply:
                    raise ValueError('主控配置读回不完整')
                config.draft_source = int(reply.get('draft_source', '-1'))
                if config.draft_source not in (0,1,2):
                    raise ValueError('Invalid draft_source in configuration reply')
                return config
            except (ValueError, KeyError, IndexError) as exc:
                self.readback_failures.append(dict(error=str(exc),lines=lines))
                if attempt==2:
                    raise ValueError('配置读回连续3次校验失败；未重发任何写操作。最后错误：'+str(exc)) from exc
                print(f'配置读回损坏或不完整，重新只读查询（{attempt+2}/3）；不重发改参。')


def display(config, group=None):
    source = getattr(config, 'draft_source', '文件')
    print(f"配置 v{config.header['version']} | ID={config.header['id']} | revision={config.header['revision']}"
          f" | 草稿={ {0: '无', 1: '屏幕', 2: '串口'}.get(source, source)}")
    print(f"观测器算法：{config.header.get('observer', '固件未报告')}")
    display_fields(config.fields, ALIASES, values=config.values, group=group)


def changed_values(before, changes):
    unsupported = set(changes) - set(before.fields)
    if unsupported:
        raise ValueError('当前固件不支持：' + ', '.join(sorted(unsupported)))
    def same_float32(name, value):
        try:
            bits = struct.unpack('<I', struct.pack('<f', value/field_scale(name)))[0] if value else 0
        except (OverflowError, struct.error):
            return False
        return bits == before.bits[name]
    return {k: v for k, v in changes.items() if not same_float32(k, v)}


def display_changes(before, changes, announce=print):
    changed = changed_values(before, changes)
    announce(f'参数差异：{len(changed)} 项（包含模式依赖自动联动项）')
    prospective = {**before.values, **changes}
    for name, value in changed.items():
        label, unit = DESCRIPTIONS.get(name, (name, ''))
        announce(f'  {name} | {label} [{unit}]: '
                 f'{format_value(name, before.values[name])} -> {format_value(name, value)}')
        role = field_role(name, prospective)
        if role:
            announce(f'    应用后用途：{role}')
    return changed


def verify_config(before, after, changes):
    if before.fields != after.fields: raise ValueError('配置版本在事务中改变')
    for name in before.fields:
        if name in changes:
            if not math.isclose(after.values[name], changes[name], rel_tol=3e-7, abs_tol=1e-12):
                raise ValueError(f'读回不符：{name} 目标={changes[name]:.9g} 实际={after.values[name]:.9g}')
        elif before.bits[name] != after.bits[name]:
            raise ValueError(f'未请求修改的参数发生变化：{name}')


def apply_changes(console, before, changes, folder, announce=print):
    changed = changed_values(before, changes)
    if before.draft_source != 0:
        raise ValueError('已有屏幕/串口草稿，请先在原入口处理；脚本不会替你覆盖或取消')
    if not changed:
        announce('参数未变化，不写 Flash。')
        return before
    backup = unique_path(Path(folder) / 'backups', 'before', '.json')
    export_config(backup, before)
    announce(f'改参前备份：{backup}')
    display_changes(before, changes, announce)
    own_draft, apply_sent = False, False
    try:
        _, reply = console.command('param begin')
        own_draft = True
        if (reply.get('revision') != before.header['revision'] or
                reply.get('id', '').lower() != before.header['id'].lower()):
            raise ValueError('备份后配置发生变化，本次改参取消，请重试')
        for name, value in changed.items():
            console.command(f'param set {name} {value:.9g}')
        console.command('param validate')
        apply_sent = True
        console.command('param apply')
        own_draft = False
        actual = console.snapshot()
        verify_config(before, actual, changes)
    except BaseException:
        if own_draft and not apply_sent:
            try:
                console.command('param cancel')
            except (OSError, ValueError):
                announce('草稿清理未确认；请 show 核对，原参数备份已保存。')
        if apply_sent:
            announce('应用未完成核验，请先 show；不自动重试、回滚或开始采集。')
        failures=getattr(console,'readback_failures',[])
        if failures:
            diagnostic=unique_path(Path(folder)/'backups','readback_error','.json')
            write_json(diagnostic,{'attempts':failures,'apply_sent':apply_sent})
            announce(f'损坏读回原文已保存：{diagnostic}')
        raise
    after_path = unique_path(Path(folder) / 'backups', 'applied', '.json')
    export_config(after_path, actual)
    announce(f"已应用并逐项核对：ID={actual.header['id']}；配置副本：{after_path}")
    return actual


def available_ports():
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise ValueError('先执行：python -m pip install pyserial') from exc
    return sorted(list_ports.comports(), key=lambda p: p.device)


def open_port(name, baud):
    try:
        import serial
    except ImportError as exc:
        raise ValueError('先执行：python -m pip install pyserial') from exc
    if name.lower() == 'auto':
        ports = available_ports()
        if len(ports) != 1:
            found = ', '.join(f'{p.device} ({p.description})' for p in ports) or '无'
            raise ValueError(f'请指定串口，当前可用：{found}')
        name = ports[0].device
    port = serial.Serial()
    port.port, port.baudrate = name, baud
    port.timeout, port.write_timeout = .05, 1
    port.dtr = port.rts = False
    try:
        port.open()
    except (OSError, serial.SerialException) as exc:
        raise ValueError(f'无法打开 {name}：{exc}\n请用 ports 查看串口，并关闭占用此串口的采集窗口或串口工具。') from exc
    try:
        port.set_buffer_size(rx_size=65536, tx_size=4096)
    except (AttributeError, NotImplementedError, OSError):
        pass
    print(f'连接：{name}，{baud} baud')
    return port


def capture(port, config, args):
    from record_identification import record
    profile = args.profile or 1
    baseline = args.profile is None
    moving = getattr(args, 'moving', False) or bool(config.values.get('equilibrium.mode',0))
    label = args.name or ('baseline' if baseline else f'p{profile:02}')
    if not re.fullmatch(r'[\w-]{1,64}', label):
        raise ValueError('--name 只接受 1～64 个中文、字母、数字、下划线、连字符')
    path = unique_path(args.out, label, '.csv')
    free = shutil.disk_usage(path.parent).free
    print(f'磁盘可用 {free/1024**3:.2f} GiB；预计本次需约 {(args.seconds*450000+32*1024**2)/1024**2:.0f} MiB（含 CSV）。')
    if free < args.seconds*450000 + 32*1024**2:
        raise ValueError('磁盘剩余空间不足以完成本次采集，请释放空间或缩短时长')
    export_config(path.with_suffix('.config.json'), config)
    ground = getattr(args, 'ground_stop', None)
    turns = getattr(args, 'stop_at_turns', None)
    generation = None
    if ground:
        console = Console(port)
        _, rear = console.command('rear status')
        if rear.get('prepared') != '1' or rear.get('stopped') != '1':
            raise ValueError('请先架空后轮完成 INIT 并确认已停桥，再开始采集')
        trace = getattr(args, 'ground_trace', None) or 'brake'
        _, armed = console.command(f'rear trace {trace}', multi=True)
        if armed.get('rear_trace') != trace:
            raise ValueError('后轮制动记录未就绪')
        generation = int(armed['generation'])
    manifest = path.with_suffix('.run.json')
    write_json(manifest, {
        'port': port.port, 'baud': args.baud, 'baseline': baseline,
        'profile': profile, 'seconds_from_recorder_start': args.seconds,
        'expected_config_id': config.header['id'], 'argv': sys.argv[1:],
        'moving': moving, 'ground_stop_rpm_ms': ground, 'rear_trace_generation': generation,
        'ground_trace': trace if ground else None,
        'stop_at_shaft_turns': turns,
        'note': getattr(args, 'note', ''),
    })
    actions = queue.Queue()

    def keyboard():
        while True:
            try:
                actions.put(input())
            except (EOFError, KeyboardInterrupt):
                actions.put('q')
                return

    with ExitStack() as stack:
        csv_file = stack.enter_context(path.open('xb'))
        raw = stack.enter_context(path.with_suffix('.bin').open('xb'))
        quality = stack.enter_context(path.with_suffix('.quality.json').open('x', encoding='utf-8'))
        extra = {}
        if moving:
            for key, suffix in (('motion_file','.motion.csv'),('slow_file','.slow.csv'),('event_file','.events.csv'),('bias_file','.bias.csv'),('momentum_file','.momentum.csv'),('equilibrium_file','.equilibrium.csv'),('fast_file','.fast.csv')):
                extra[key] = stack.enter_context(path.with_suffix(suffix).open('xb'))
            extra['markers_file'] = stack.enter_context(path.with_suffix('.markers.jsonl').open('x',encoding='utf-8'))
            extra['rear_commands_file'] = stack.enter_context(path.with_suffix('.commands.jsonl').open('x',encoding='utf-8'))
            print('联合采集：主数据 500 Hz，后轮/转向 20 Hz，慢参考 10 Hz。输入 m 标签 添加人工标记。')
            print('另存 .equilibrium.csv：平衡位置估计、候选参考与门控（启用时10 Hz）。')
            print('另存 .bias.csv：行进慢参考估计与门控。')
            print('另存 .momentum.csv：双向飞轮余量、漂移趋势与慢参考协调；静止时同样记录。')
            if ground:
                if turns is not None:
                    print(f'预计在距起点 {turns:g} 个电机轴圈处停车，行驶时长为兜底上限。')
                print(f'落地试验 {ground[0]} rpm × {ground[1]} ms，切零后速度连续 200 ms 在 ±2 rpm 内停桥，最长制动 5 s。补读文件 {manifest}')
            else:
                print('Recording ready 后可输入 rear speed 20 / rear speed 30 / rear status；rear stop 关闭后轮。')
        threading.Thread(target=keyboard, daemon=True).start()
        print(f'记录：{path}')
        print('等 Recording ready 后按原方式启动平衡。' +
              ('本次为无激励采集，Enter 不注入。' if baseline else '平衡稳定后按 Enter 开始激励。'))
        print('q 或 Ctrl+C 结束采集并排空；结束采集不停止平衡。')
        print(f'总时限 {args.seconds:g} 秒，从采集器开始计时，含等待启动时间。')
        if getattr(args, 'note', ''):
            print(f'实验备注：{args.note}')
        print(capture_help(moving, baseline, ground=bool(ground)))
        record(port, raw, csv_file, quality, profile=profile, actions=actions,
               seconds=args.seconds, baseline=baseline, expected_config=config, moving=moving,
               announce=announce_capture, on_progress=display_progress,
               progress_interval=getattr(args, 'progress', 0), ground_stop=ground,
               stop_at_turns=turns, **extra)
    if ground:
        from rear_ground import fetch, save_main_travel
        save_main_travel(manifest)
        with path.with_suffix('.commands.jsonl').open(encoding='utf-8') as log:
            commands = [json.loads(line) for line in log]
        if any(entry.get('event') == 'request' and entry.get('command', '').startswith('rear ground ')
               for entry in commands):
            try:
                fetch(Console(port), manifest)
            except (OSError, ValueError, KeyError) as exc:
                print(f'后轮导出未完成：{exc}。保持后轮供电，可用 rear-fetch 补读 {manifest}')
    recorded_quality = json.loads(path.with_suffix('.quality.json').read_text(encoding='utf-8'))
    display_quality(recorded_quality)
    if moving:
        from moving_overview import render
        try:
            print(f'同步概览：{render(path)}')
        except (OSError, ValueError, KeyError) as exc:
            print(f'原始数据已保存，概览未生成：{exc}')
    print(f'数据文件：{path}\n配置快照：{path.with_suffix(".config.json")}\n'
          f'实验信息：{path.with_suffix(".run.json")}\n输出目录：{path.parent.resolve()}')


def parser():
    p = argparse.ArgumentParser(
        description='自行车命令行调试助手：查看参数、停车调参、采集记录（配置 v5–v17）。',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='常用示例（在工程根目录执行）：\n'
               '  python tools/bike.py ports\n'
               '  python tools/bike.py show --port COM11\n'
               '  python tools/bike.py fields --group dynamic\n'
               '  python tools/bike.py set Rlow=12.5 mode=shadow --dry-run\n'
               '  python tools/bike.py record --moving --name baseline --note "平地基线"\n'
               '  python tools/bike.py record --help\n\n'
               '串口、波特率和输出目录选项可放在动作前或后。\n'
               '采集中的 q / Ctrl+C 只结束记录；平衡和后轮仍由原控制流程停止。')

    def connection_options(target, child=False):
        def default(value):
            return argparse.SUPPRESS if child else value
        target.add_argument('--port', default=default('COM11'), help='默认 COM11；auto 仅在唯一串口时自动选择')
        target.add_argument('--baud', type=int, default=default(921600), help='波特率，默认 921600')
        target.add_argument('--out', type=Path,
                            default=default(ROOT / 'experiments' / f'{datetime.now():%Y-%m-%d}_debug'),
                            help='备份和采集目录，默认 experiments/日期_debug')

    connection_options(p)
    sub = p.add_subparsers(dest='action', title='操作')
    def command(name, help):
        target = sub.add_parser(name, help=help, description=help)
        connection_options(target, child=True)
        return target
    command('ports', '列出可用串口；不连接设备')
    s = command('rear-fetch', '经主控补读已停桥的后轮制动记录')
    s.add_argument('manifest', type=Path, help='本次采集的 .run.json')
    s.add_argument('--cancel-output', action='store_true', help='断线后先结束主控残留的串口输出任务')
    s = command('fields', '离线查看参数中文说明、单位和短名')
    s.add_argument('--group', choices=GROUPS, help='只显示指定参数组')
    s = command('show', '查看实际参数和草稿来源，按控制功能分组')
    s.add_argument('--group', choices=GROUPS, help='只显示指定参数组')
    s = command('set', '停车时整组改参，自动备份和读回；例 K=100 Rlow=12.5')
    s.add_argument('values', nargs='+')
    s.add_argument('--dry-run', action='store_true', help='只读取当前配置、预览差异；不写参数或文件')
    s = command('save', '导出完整参数到电脑；不会占用板端备份槽')
    s.add_argument('file', type=Path)
    s = command('load', '恢复完整导出配置，自动备份当前配置')
    s.add_argument('file', type=Path)
    s.add_argument('--dry-run', action='store_true', help='只读取当前配置、预览恢复差异')
    s = command('record', '自动命名采集；默认无激励，--profile N 选择辨识')
    s.add_argument('--name', help='实验名称，支持中文、字母、数字、下划线和连字符')
    s.add_argument('--ground-trace', choices=['drive', 'brake'],
                   help='drive 从起步每 24 ms 记录，brake 默认围绕切零每 4 ms 记录')
    s.add_argument('--ground-stop', type=int, nargs=2, metavar=('RPM', 'DRIVE_MS'),
                   help='落地起停试验，自动启用 --moving，手动输入 g 后执行一次')
    s.add_argument('--stop-at-turns', type=float, metavar='TURNS',
                   help='从 g 起沿指令方向的目标电机轴圈数，按 PI4 落地数据提前切零')
    s.add_argument('--moving', action='store_true', help='500 Hz 平衡与低频后轮/转向/慢参考联合采集；不注入')
    s.add_argument('--profile', type=int, choices=range(1, 23), help='辨识档位，省略为无激励基线')
    s.add_argument('--seconds', type=float, help='总时限，包含准备等待；基线默认300秒，辨识360秒，档位21为600秒')
    s.add_argument('--set', dest='values', nargs='+', default=[], help='采集前批量改参，随后读回核对')
    s.add_argument('--observer', choices=['off','shadow','on'], help='采集前设置观测器模式；可用一次命令分别测试三种模式')
    s.add_argument('--note', default='', help='实验条件/备注，写入同名 .run.json')
    s.add_argument('--progress', type=float, default=0, help='进度输出间隔（秒），默认0不自动显示；设为5则每5秒显示，仍可输入 status')
    s.add_argument('--dry-run', action='store_true', help='只读取配置、预览参数与采集计划；不开始采集')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if args.action is None:
        p.print_help()
        return
    try:
        if args.action == 'fields':
            print('离线参数字典（配置 v5–v17）；设备可用字段以 show 为准。数值使用所列单位。')
            display_fields(FIELDS, ALIASES, group=args.group)
            print('\n模式依赖：mode=shadow/on 自动启用 filter；slow=shadow/on 自动启用 mode 和 filter。')
            print('momentum=on 要求已有 slow=on；不会隐式更改慢参考或主反馈。')
            return
        if args.action == 'ports':
            ports = available_ports()
            for port in ports:
                print(f'{port.device:12} {port.description} | {port.hwid}')
            if not ports:
                print('未发现串口。请检查设备连接和驱动。')
            else:
                print('连接示例：python tools/bike.py show --port ' + ports[0].device)
            return
        if args.baud <= 0:
            raise ValueError('baud 必须为正数')
        values = list(getattr(args, 'values', []))
        if args.action == 'record' and getattr(args, 'observer', None) is not None:
            values.append('observer=' + args.observer)
        changes = assignments(values, resolve=False)
        if args.action == 'load':
            changes = load_config(args.file).values
        if args.action == 'save' and args.file.exists():
            raise FileExistsError(f'不覆盖已有文件：{args.file}')
        if args.action == 'record':
            if args.stop_at_turns is not None and (not args.ground_stop or
                    not math.isfinite(args.stop_at_turns) or args.stop_at_turns <= 0):
                raise ValueError('--stop-at-turns 需要 --ground-stop 和有限的正轴圈数')
            if args.ground_trace and not args.ground_stop:
                raise ValueError('--ground-trace 需要 --ground-stop')
            if args.ground_stop:
                rpm, duration = args.ground_stop
                if not 0 < abs(rpm) < 2000 or not 1 <= duration < 600000:
                    raise ValueError('ground-stop 需要非零转速 |rpm| < 2000，行驶时长 1..599999 ms')
                args.moving = True
            if args.moving and args.profile is not None:
                raise ValueError('--moving 与 --profile 不能同时使用')
            if args.seconds is None:
                args.seconds = 600 if args.profile == 21 else 360 if args.profile else 300
            if not 0 < args.seconds < 3600:
                raise ValueError('--seconds 应大于 0 且小于 3600')
            if not math.isfinite(args.progress) or args.progress < 0:
                raise ValueError('--progress 应为大于等于 0 的有限秒数')
            if args.name and not re.fullmatch(r'[\w-]{1,64}', args.name):
                raise ValueError('--name 只接受 1～64 个中文、字母、数字、下划线、连字符')
        with open_port(args.port, args.baud) as port:
            console = Console(port)
            if args.action == 'rear-fetch':
                from rear_ground import fetch
                if args.cancel_output:
                    from record_debug import cancel_output
                    cancel_output(port)
                fetch(console, args.manifest)
                return
            config = console.snapshot()
            if args.action != 'load':
                changes = assignments(values, current=config.values)
            # A pre-LQR full backup restores the legacy controller explicitly;
            # never silently leave a newly added ON mode outside that backup.
            if args.action == 'load' and 'lqr.mode' in config.fields:
                changes.setdefault('lqr.mode', 0.0)
                if 'lqr.feedback_profile' in config.fields:
                    changes.setdefault('lqr.feedback_profile',0.0)
            if getattr(args, 'dry_run', False):
                display_changes(config, changes)
                if config.draft_source != 0:
                    print('注意：当前有未处理草稿，实际改参/采集会被拒绝。')
                if args.action == 'record':
                    kind = '行进联合采集' if args.moving else f'辨识 profile {args.profile}' if args.profile else '无激励基线'
                    print(f'采集计划：{kind} | 时限 {args.seconds:g}s（含等待） | 输出 {args.out.resolve()}')
                print('只读预览完成；未写参数、未创建文件、未开始采集。参数是否可应用以固件校验为准。')
            elif args.action == 'show':
                display(config, group=args.group)
            elif args.action == 'save':
                export_config(args.file, config)
                print(f'已保存实际参数：{args.file}（不含未应用草稿）')
            else:
                if changes:
                    config = apply_changes(console, config, changes, args.out)
                if args.action == 'record':
                    if config.draft_source != 0:
                        raise ValueError('存在未处理草稿，请先处理后再采集')
                    capture(port, config, args)
    except (OSError, ValueError, KeyError, TypeError, KeyboardInterrupt) as exc:
        p.exit(1, f'操作结束：{exc}\n未自动启动或停止平衡；如已开始采集，部分文件保留。\n')


if __name__ == '__main__':
    main()
