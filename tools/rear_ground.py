"""Download the rear controller's brake window through the main controller."""
import csv
import json
import math
from pathlib import Path
import struct
import time
import zlib

COLUMNS = 'index,t_ms,encoder,rpm_x10,target_x10,i_ma,cmd_ma,ref_ma,iq_ma,id_ma,adc_age_ms,filtered_rpm_x10,p_ma'


def fields(line):
    return dict(token.split('=', 1) for token in line.split() if '=' in token)


def shaft_turns_between(motion, start, duration):
    """Trapezoidal integral clipped to both markers. Require contiguous coverage."""
    if duration is None or duration <= 0:
        return None
    turns, covered = 0.0, 0
    previous = None
    for row in motion:
        t = (int(row['ms']) - start + 2**31) % 2**32 - 2**31
        rpm = float(row['rear_actual_rpm'])
        if int(row.get('rear_age_ms', 0)) > 80:
            rpm = math.nan
        if previous is not None:
            t0, v0 = previous
            lo, hi = max(0, t0), min(t, duration)
            if hi > lo:
                if lo != covered or t-t0 > 150 or not (math.isfinite(v0) and math.isfinite(rpm)):
                    return None
                slope = (rpm-v0) / (t-t0)
                turns += (2*v0 + slope*(lo+hi-2*t0)) * (hi-lo) / 120000
                covered = hi
                if covered == duration:
                    return turns
        previous = t, rpm
    return None


def save_main_travel(manifest):
    """Integrate the G474 speed feedback from the zero command to its stop request."""
    prefix = manifest.name.removesuffix('.run.json')
    def read(suffix):
        with (manifest.parent / (prefix + suffix)).open(encoding='ascii') as stream:
            return list(csv.DictReader(stream))
    events = read('.events.csv')
    reasons = {'60002': 'drive_timeout', '60005': 'distance', '60006': 'feedback_gap'}
    edge = next((e for e in events if e['event']=='6' and e['a'] in reasons), None)
    if edge is None:
        return
    brake = int(edge['ms'])
    stop = next((e for e in events if e['event']=='6' and e['a'] in ('60003','60004')), None)
    stop_ms = (int(stop['ms']) - brake) % 2**32 if stop else None
    endpoints = [(500, 'shaft_turns_500ms'), (stop_ms, 'shaft_turns_to_stop_request')]
    result = dict(source='main_speed_feedback', stop_after_zero_ms=stop_ms,
                  settled=None if stop is None else stop['a']=='60003',
                  shaft_turns_500ms=None, shaft_turns_to_stop_request=None)
    direction = None
    reverse_peak = 0.0
    previous = None
    turns = 0.0
    started = False
    motion = read('.motion.csv')
    for row in motion:
        t = (int(row['ms']) - brake + 2**31) % 2**32 - 2**31
        speed = float(row['rear_actual_rpm'])
        target = float(row.get('rear_target_rpm', 'nan'))
        if t < 0 and math.isfinite(target) and target:
            direction = math.copysign(1, target)
        if direction and stop_ms is not None and 0 <= t <= stop_ms and math.isfinite(speed):
            reverse_peak = max(reverse_peak, -direction * speed)
        if previous is not None:
            t0, v0 = previous
            dt = t - t0
            if t > 0 and t0 <= 0:
                started = True
            if started:
                if not (0 < dt <= 150 and math.isfinite(speed) and math.isfinite(v0)):
                    break
                lo = max(0, t0)
                v_lo = v0 + (speed - v0) * (lo-t0)/dt
                for end, key in endpoints:
                    if end is not None and lo <= end <= t:
                        v_end = v0 + (speed - v0) * (end-t0)/dt
                        result[key] = round(turns + (v_lo+v_end)*(end-lo)/120000, 5)
                turns += (v_lo+speed)*(t-lo)/120000
        previous = t, speed
    result['peak_reverse_rpm_before_stop'] = (round(reverse_peak, 2) if direction and
                                             result['shaft_turns_to_stop_request'] is not None else None)
    result['brake_trigger'] = reasons[edge['a']]
    config = json.loads(manifest.read_text(encoding='utf-8')) if manifest.exists() else {}
    goal = config.get('stop_at_shaft_turns')
    if goal is not None:
        start = next((int(e['ms']) for e in events if e['event']=='6' and e['a']=='60001'), None)
        end = int(stop['ms']) if stop else None
        source = 'stop_marker' if stop else None
        log = manifest.parent / (prefix + '.commands.jsonl')
        if end is None and log.exists():
            for entry in map(json.loads, log.read_text(encoding='utf-8').splitlines()):
                if entry.get('reason') == 'rear_output_disabled' and (int(entry['ms'])-brake) % 2**32 < 6000:
                    end, source = int(entry['ms']), 'rear_output_disabled'
                    break
        total = None
        if start is not None and end is not None:
            signed = shaft_turns_between(motion, start, (end-start) % 2**32)
            if signed is not None:
                total = signed * (1 if config['ground_stop_rpm_ms'][0] > 0 else -1)
        result.update(goal_shaft_turns=goal, endpoint_source=source,
                      directed_shaft_turns=None if total is None else round(total, 5),
                      endpoint_error_turns=None if total is None else round(total-goal, 5))
    out = manifest.parent / (prefix + '.travel.json')
    out.write_text(json.dumps(result, indent=2), encoding='ascii')


def brake_travel(after, cpr, direction, settled_ms, period_ms):
    """Net motor-shaft turns, positive in calibrated encoder direction.
    Check the encoder wrap against signed speed and interpolate the 500 ms endpoint.
    """
    travel = dict(shaft_turns_500ms=None, shaft_turns_to_low_speed=None,
                  shaft_turns_to_last_sample=None)
    rev = 0.0
    elapsed = 0
    if settled_ms == 0:
        travel['shaft_turns_to_low_speed'] = 0.0
    previous = after[0]
    for row in after[1:]:
        dt = (row[1] - previous[1]) % 2**32
        if not 0 < dt <= 2 * period_ms:
            return travel
        # Predict the branch of the wrapped encoder from mean endpoint speed.
        # Discard ambiguous intervals while retaining earlier valid endpoints.
        raw = row[2] - previous[2]
        expected = (previous[3]+row[3]) * direction * dt * cpr / 1200000
        delta = raw + round((expected - raw) / cpr) * cpr
        if abs(delta - expected) > cpr / 4:
            return travel
        step = direction * delta / cpr
        if elapsed < 500 <= elapsed+dt:
            travel['shaft_turns_500ms'] = round(rev + step * (500-elapsed)/dt, 5)
        elapsed += dt
        rev += step
        if elapsed == settled_ms:
            travel['shaft_turns_to_low_speed'] = round(rev, 5)
        previous = row
    travel['shaft_turns_to_last_sample'] = round(rev, 5)
    return travel


def save_window(lines, generation, base, drive_info=None):
    header = {}
    end = {}
    rows = {}
    malformed = 0
    for line in lines:
        if line.startswith('OK SPEEDTRACE source='):
            header = fields(line)
        elif line.startswith('OK SPEEDTRACE END '):
            end = fields(line)
        elif line.startswith('SPEEDTRACE_ROW '):
            try:
                row = tuple(map(int, line.split()[1].split(',')))
                index, tick, encoder, rpm, target, i, cmd, ref, iq, id_ma, age, filt, p = row
                if (index in rows or not 0 <= index < 512 or
                        any(value % 10 for value in (i, cmd, ref, iq, id_ma, p))):
                    raise ValueError()
                raw = struct.pack('<IiHH8h', tick, rpm, encoder, age, i//10, cmd//10,
                                  iq//10, id_ma//10, ref//10, target, filt, p//10)
                rows[index] = row, raw
            except (IndexError, ValueError, struct.error):
                malformed += 1
    if header.get('generation') != str(generation) or header.get('schema') != '2':
        raise ValueError(f'后轮记录代号或格式无法核对，串口原文已保存到 {base}.txt')
    n = int(header['samples'])
    period = int(header.get('period_ms', 4))
    if period not in (4, 24):
        raise ValueError(f'未知采样周期 {period} ms')
    crc = zlib.crc32(struct.pack('<11I', 1, 2, n, 512, period, 1, int(header['cpr']),
        int(header['zero']), int(header['limit_ma']), int(header['fault']), int(header['edir']) & 0xffffffff))
    with Path(f'{base}.csv').open('x', encoding='ascii') as out:
        print(COLUMNS, file=out)
        for index in sorted(rows):
            row, raw = rows[index]
            print(','.join(map(str, row)), file=out)
            crc = zlib.crc32(raw, crc)
    ok = (not malformed and set(rows) == set(range(n)) and end.get('samples') == str(n)
          and end.get('crc32', '').lower() == f'{crc:08x}')
    edge = next((idx for idx in sorted(rows) if idx-1 in rows and rows[idx-1][0][4]
                 and rows[idx][0][4] == 0), None)
    result = dict(generation=generation, period_ms=period, expected_rows=n, received_rows=len(rows),
                  crc_verified=ok, malformed_rows=malformed, brake_index=edge)
    if drive_info is not None:
        result.update(drive_info)
    if edge is not None:
        after = [rows[idx][0] for idx in sorted(rows) if idx >= edge]
        result['brake_foc_ms'] = after[0][1]
        result['rpm_at_zero_command'] = after[0][3] / 10
        result['peak_abs_iq_after_zero_ma'] = max(abs(row[8]) for row in after)
        # Require adjacent samples throughout a 100 ms dwell; never bridge a missing row.
        settled_start = previous = None
        for row in after:
            if abs(row[3]) > 20:
                settled_start = None
            elif (settled_start is None or previous is None or row[0] != previous[0]+1
                  or (row[1] - previous[1]) % 2**32 != period):
                settled_start = row[1]
            if settled_start is not None and (row[1]-settled_start) % 2**32 >= 100:
                break
            previous = row
        else:
            settled_start = None
        result['settle_2rpm_100ms_ms'] = (None if settled_start is None else
                                          (settled_start - after[0][1]) % 2**32)
        result.update(brake_travel(after, int(header['cpr']), int(header['edir']),
                                   result['settle_2rpm_100ms_ms'], period))
    Path(f'{base}.json').write_text(json.dumps(result, indent=2), encoding='ascii')
    print(f'后轮制动记录 {base}.csv，收到 {len(rows)}/{n} 行，CRC 校验 {ok}，零速切换行 {edge}')


def fetch(console, manifest):
    manifest = Path(manifest)
    info = json.loads(manifest.read_text(encoding='utf-8'))
    generation = info['rear_trace_generation']
    deadline = time.monotonic() + 8
    while True:
        _, status = console.command('rear trace status', multi=True)
        if status.get('generation') != str(generation):
            raise ValueError('后轮记录代号已变化，无法匹配本次试验')
        if status.get('readable') == '1':
            _, rear = console.command('rear status')
            if rear.get('stopped') == '1':
                break
        if time.monotonic() >= deadline:
            raise ValueError('后轮记录尚未冻结或停桥尚未确认，停车后用 rear-fetch 补读')
        time.sleep(.2)
    drive_info = None
    if status.get('drive_info_query') == '1':
        try:
            _, diag = console.command('rear trace info', multi=True)
        except (OSError, ValueError) as exc:
            print(f'附加起步与母线记录未读到，继续导出速度记录：{exc}')
        else:
            if diag.get('generation') != str(generation):
                raise ValueError('后轮记录代号已变化')
            drive_info = dict(launch_eligible=(bool(int(diag['launch_eligible']))
                                               if diag['launch_observed'] == '1' else None),
                              brake_peak_mv=int(diag['brake_peak_mv']) or None)
    prefix = manifest.name.removesuffix('.run.json')
    base = manifest.parent / f'{prefix}.rear'
    attempt = 1
    while Path(f'{base}.txt').exists():
        attempt += 1
        base = manifest.parent / f'{prefix}.rear-{attempt}'
    raw = Path(f'{base}.txt')
    try:
        with raw.open('x', encoding='ascii', buffering=1) as out:
            console.command('rear trace fetch', multi=True, timeout=180,
                            on_line=lambda s: print(s, file=out))
    finally:
        with raw.open(encoding='ascii') as source:
            if raw.stat().st_size:
                save_window(source, generation, base, drive_info)
