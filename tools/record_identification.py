"""Record identification schema 2..8. Never starts/stops balance automatically.

Configure with vehicle STOP; then start balance with existing hardware controls.
Enter 's' (or Enter) to explicitly request injection, 'a' to abort injection,
'q' or Ctrl+C to abort injection and stop/drain recording. One COM owner.
Moving capture additionally accepts explicit rear speed/status/stop commands.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import queue
import re
import threading
import time

from debug_binary import CaptureDecoder, REPLY, META
from identification_blocks import block_schedule, block_name
from dynamic_feedback import validate_metadata
from rear_diagnose import diag_complete
from moving_capture import MOTION, EVENT, BIAS, MOMENTUM, EQUILIBRIUM, FAST, LAYOUTS
from bike_view import capture_help, display_progress


class RearDiagnosticTrigger:
    """One read-only snapshot per capture on rear fault or observed output-off edge."""
    def __init__(self):
        self.enabled = None
        self.sent = False

    def observe(self, kind, payload, bias_version):
        if self.sent or kind not in (MOTION, EVENT, BIAS):
            return None
        values = LAYOUTS[kind].unpack(payload)
        reason = None
        if kind == BIAS:
            if bias_version >= 3 and values[9] & 1048576:
                reason = 'rear_fault_flag'
        else:
            if kind == EVENT and values[2] != 1:
                return None
            flags = values[5] if kind == MOTION else values[4]
            enabled = bool(flags & 8)
            if self.enabled is True and not enabled:
                # Includes intentional stops; this is evidence, not a fault verdict.
                reason = 'rear_output_disabled'
            self.enabled = enabled
        if reason:
            self.sent = True
            return dict(reason=reason, tick=values[0], ms=values[1])
        return None


MOVING_HELP = ('Commands: rear speed RPM [MS]=run/update (no MS: continuous); '
               'rear speed=query target; rear status=query feedback; rear diag=query first-stop diagnostics; rear stop=disable rear; '
               'm LABEL=marker; q=stop recording only.')


def parse_rear_command(action):
    """Allow only explicit rear speed, query and stop commands, never passthrough."""
    parts = action.lower().split()
    if parts in (['rear', 'stop'], ['rear', 'status'], ['rear', 'speed'], ['rear', 'diag']):
        return ' '.join(parts)
    if len(parts) in (3, 4) and parts[:2] == ['rear', 'speed']:
        if not re.fullmatch(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?', parts[2]):
            raise ValueError('RPM must be a finite number.')
        rpm = float(parts[2])
        if not math.isfinite(rpm) or abs(rpm) > 3.402823466e38:
            raise ValueError('RPM is outside the finite firmware float range.')
        command = f'rear speed {rpm:.9g}'
        if len(parts) == 4:
            if not re.fullmatch(r'[0-9]{1,6}', parts[3]) or not 1 <= int(parts[3]) <= 600000:
                raise ValueError('Duration must be 1..600000 ms; omit it for continuous running.')
            command += f' {int(parts[3])}'
        return command
    raise ValueError('Use rear speed RPM [MS], rear speed, rear status, rear diag, or rear stop.')


def rejection_hint(reply, sample):
    """Use board diagnostics when present; label legacy telemetry as an estimate."""
    fields = dict(token.split("=", 1) for token in reply.split() if "=" in token)
    if fields.get("reason") == "WHEEL_SPEED":
        return (f"Wheel speed {fields.get('wheel_rpm', '?')} rpm; start requires abs(speed) < "
                f"{fields.get('start_limit_rpm', '?')} rpm. Wait for a stable lower speed, then explicitly press Enter again.")
    if fields.get("reason") == "NOT_BALANCING":
        return "Use the vehicle controls to enter BALANCE before requesting injection."
    if fields.get("code") == "IDENT_NOT_READY" and "reason" not in fields and sample:
        return (f"Legacy firmware did not report a reason. Latest received sample: mode={sample['mode']}, "
                f"wheel_rpm={sample['wheel_rpm']:.1f}, phase={sample['ident_phase']}. "
                "This firmware requires BALANCE and abs(wheel_rpm) < 500 to start; this sample may lag the board.")
    return None


def record(port, raw, csv_file, quality, *, profile, actions, seconds=None,
           clock=time.monotonic, announce=print, rate_filter=None, baseline=False, dynamic=None,
           observer=None, expected_config=None, moving=False, motion_file=None, slow_file=None,
           event_file=None, markers_file=None, rear_commands_file=None, bias_file=None, periodic_file=None, momentum_file=None, equilibrium_file=None, fast_file=None,
           on_progress=None, progress_interval=5, ground_stop=None, stop_at_turns=None):
    if not math.isfinite(progress_interval) or progress_interval < 0:
        raise ValueError('progress_interval must be finite and nonnegative')
    if moving and not baseline:
        raise ValueError('Moving capture is baseline-only; use the existing mode for injection')
    if seconds is None:
        seconds = 600 if profile == 21 else 240
    if dynamic in ('shadow', 'on'):
        if rate_filter not in (None, 'on'):
            raise ValueError('Dynamic shadow/on requires --rate-filter on')
        rate_filter = 'on'
    from config_contract import parameter_commands
    decoder = CaptureDecoder(csv_file, expected_id=9001, moving=moving,
                             motion_file=motion_file, slow_file=slow_file, event_file=event_file, bias_file=bias_file, periodic_file=periodic_file, momentum_file=momentum_file, equilibrium_file=equilibrium_file, fast_file=fast_file)
    began = last_rx = last_flush = clock()
    last_quality = began
    last_progress = began
    last_sample_at = None
    last_momentum_at = None
    last_fast_at = None
    last_equilibrium_at = None
    marker_id = 0
    runtime_request = 10000
    rear_requests = {}
    rear_diagnostic_trigger = RearDiagnosticTrigger()
    config_ok = False
    record_ack = False
    record_schema = None
    stopping = None
    last_beat = began
    start_requested = False
    terminal_at = None
    phase = None
    ground_sent = False
    ready_announced = False
    startup_error = None
    total = 0
    filter_verified = rate_filter is None
    dynamic_verified = dynamic is None
    dynamic_info = None
    filter_metadata_mode = None
    block_metadata = {}
    schedule = None
    blocks_verified = profile < 17
    previous_block = None
    requested_mode = {None:None, 'off':0, 'shadow':1, 'on':2}[rate_filter]
    requested_dynamic = {None:None, 'off':0, 'shadow':1, 'on':2}[dynamic]
    requested_observer = {None:None, 'off':0, 'shadow':1, 'on':2}[observer]
    configuration = list(enumerate(
        parameter_commands(dynamic=dynamic,rate_filter=rate_filter,observer=observer),start=8990))
    configuration_index = 0

    def send(request, command):
        port.write(f"@{request} {command}\n".encode("ascii"))

    def rear_log(event, request, **fields):
        if rear_commands_file is not None:
            rear_commands_file.write(json.dumps(dict(event=event, request_id=request,
                host_elapsed_s=clock()-began, **fields), ensure_ascii=False) + '\n')
            rear_commands_file.flush()

    def send_rear(command, **context):
        nonlocal runtime_request
        runtime_request += 1
        rear_requests[runtime_request] = dict(command=command, sent_at=clock(), state='pending',
                                              replies=[], **context)
        rear_log('request', runtime_request, command=command, **context)
        send(runtime_request, command)
        announce(f'Rear request {runtime_request} sent: {command}; awaiting board reply.')

    def stop():
        nonlocal stopping
        send(9004, "ident abort")
        send(9002, "capture stop")
        stopping = clock()
        announce('[排空中] 已请求结束采集，等待板端结束帧；平衡和后轮继续运行。')

    def report_progress(now):
        """Send a structured snapshot without querying the board or changing state."""
        nonlocal last_progress
        stage = ('ended' if decoder.end is not None else 'draining' if stopping is not None
                 else 'recording' if ready_announced else 'preparing')
        snapshot = dict(stage=stage, elapsed_s=max(0, now-began), limit_s=seconds,
                        samples=decoder.samples, tick_gaps=decoder.sample_tick_gaps,
                        crc_errors=decoder.wire.stats['crc_errors'],
                        sample=dict(decoder.last_sample) if decoder.last_sample else None,
                        sample_age_s=None if last_sample_at is None else max(0, now-last_sample_at))
        snapshot['fast'] = decoder.auxiliary.last_fast
        snapshot['fast_age_s'] = None if last_fast_at is None else max(0, now-last_fast_at)
        snapshot['equilibrium'] = decoder.auxiliary.last_equilibrium
        snapshot['equilibrium_age_s'] = None if last_equilibrium_at is None else max(0, now-last_equilibrium_at)
        snapshot['momentum'] = decoder.auxiliary.last_momentum
        snapshot['momentum_age_s'] = None if last_momentum_at is None else max(0, now-last_momentum_at)
        (on_progress or display_progress)(snapshot)
        last_progress = now

    def configure_next():
        if configuration_index < len(configuration):
            send(*configuration[configuration_index])
        else:
            send(9000, f'ident configure {profile}')

    def missing_startup():
        missing = []
        if expected_config is not None:
            if not decoder.config.header or not decoder.config.complete():
                missing.append('complete expected configuration')
            elif decoder.config.bits != expected_config.bits:
                missing.append('matching expected configuration')
        if not record_ack:
            missing.append("ident record acknowledgement (sample_schema=2/3/4)")
        if not filter_verified:
            missing.append('matching rate filter metadata')
        if not dynamic_verified:
            missing.append('matching dynamic feedback metadata')
        if requested_observer is not None and decoder.config.values.get('observer.mode') != requested_observer:
            missing.append('matching observer configuration')
        if not blocks_verified:
            missing.append('validated phase-block schedule')
        if decoder.begin is None:
            missing.append("binary BEGIN")
        else:
            missing.extend(prefix.decode("ascii").strip() for prefix in decoder.missing_metadata())
        return missing

    try:
        configure_next()
        while True:
            try:
                now = clock()
                if stopping is None and now-began >= seconds:
                    announce("Time limit: cancelling injection and draining capture; balance is unchanged.")
                    stop()
                if stopping is not None and now-stopping > 30:
                    raise TimeoutError("Capture did not finish draining")
                if not config_ok and now-began > 10:
                    raise TimeoutError("No configuration acknowledgement")
                if config_ok and decoder.begin is None and now-last_rx > 10:
                    raise TimeoutError("No identification BEGIN")
                if decoder.begin and now-last_rx > 3 and stopping is None:
                    announce("No incoming data: cancelling injection.")
                    stop()
                if on_progress is not None and progress_interval and now-last_progress >= progress_interval:
                    report_progress(now)
                for request, entry in rear_requests.items():
                    if entry['state'] == 'pending' and now-entry['sent_at'] >= 2:
                        entry['state'] = 'unconfirmed'
                        rear_log('timeout', request, command=entry['command'])
                        announce(f"Rear command {request}: no reply within 2 s; execution unconfirmed. No automatic retry.")
                while not actions.empty():
                    original_action = actions.get_nowait().strip()
                    action = original_action.lower()
                    if action == 'status':
                        report_progress(now)
                    elif action in ('h', 'help', '?'):
                        announce(capture_help(moving, baseline, ground=ground_stop is not None))
                    elif action in ("s", ""):
                        missing = missing_startup()
                        if baseline:
                            announce("Baseline-only capture: injection disabled; q ends recording, balance continues.")
                        elif stopping is not None:
                            announce("Capture is stopping; start was not queued.")
                        elif missing:
                            announce("Capture not ready; missing: " + ", ".join(missing) +
                                     ". Start was not queued.")
                        elif decoder.end is not None:
                            announce("Capture has ended; start was not queued.")
                        elif start_requested:
                            announce("Start already requested; no automatic restart.")
                        else:
                            send(9003, "ident start")
                            start_requested = True
                            last_beat = now
                    elif action == 'g' and ground_stop is not None:
                        if ground_sent:
                            announce('Ground trial already requested. No repeat in this recording.')
                        elif not ready_announced or stopping is not None or decoder.end is not None:
                            announce('Wait for Recording ready. No ground trial queued.')
                        else:
                            ground_sent = True
                            rpm, drive_ms = ground_stop
                            command = f'rear ground {rpm} {drive_ms}'
                            if stop_at_turns is not None:
                                command += f' {stop_at_turns:.9g}'
                            send_rear(command)
                    elif action == "a":
                        send(9004, "ident abort")
                        announce("Injection cancellation requested; balance continues.")
                    elif action == "q" and stopping is None:
                        stop()
                    elif moving and action.split()[:1] == ['rear']:
                        try:
                            command = parse_rear_command(action)
                        except ValueError as exc:
                            announce(str(exc))
                            continue
                        # An explicit rear stop remains available before readiness
                        # or while draining. Never queue a later automatic start.
                        if command != 'rear stop' and (not ready_announced or
                                stopping is not None or decoder.end is not None):
                            announce('Rear command not sent: wait for Recording ready; capture must not be stopping.')
                            continue
                        if ground_stop is not None and command.split()[1] not in ('status', 'diag', 'stop'):
                            announce('Ground recording: use g for the timed trial or rear stop to disable the rear.')
                            continue
                        send_rear(command)
                    elif moving and action.startswith('m ') and stopping is None:
                        label = original_action[2:].strip()
                        if not label or len(label) > 120 or missing_startup():
                            announce('Marker needs ready capture and 1..120 characters after m.')
                            continue
                        marker_id += 1
                        runtime_request += 1
                        if markers_file is not None:
                            markers_file.write(json.dumps(dict(marker=marker_id, label=label,
                                host_elapsed_s=clock()-began), ensure_ascii=False) + '\n')
                            markers_file.flush()
                        send(runtime_request, f'capture mark {marker_id}')
                        announce(f'Marker {marker_id} requested; MCU event confirms receipt, not contact onset.')
                    else:
                        announce('未知命令。\n' + capture_help(moving, baseline, ground=ground_stop is not None))
                if start_requested and stopping is None and now-last_beat >= .3:
                    send(9005, "ident heartbeat")
                    last_beat = now
                data = port.read(min(8192, max(1, getattr(port, "in_waiting", 0))))
                if not data:
                    continue
                raw.write(data); total += len(data); last_rx = clock()
                previous_samples = decoder.samples
                decoded_events = decoder.feed(data)
                if decoder.samples != previous_samples:
                    last_sample_at = last_rx
                for kind, payload in decoded_events:
                    if kind == MOMENTUM:
                        last_momentum_at = last_rx
                    if kind == FAST:
                        last_fast_at = last_rx
                    if kind == EQUILIBRIUM:
                        last_equilibrium_at = last_rx
                    if moving and ready_announced and stopping is None and decoder.end is None:
                        trigger = rear_diagnostic_trigger.observe(kind, payload, decoder.auxiliary.bias_version)
                        if trigger:
                            send_rear('rear diag', automatic=True, **trigger)
                    if kind == META and profile >= 17:
                        for prefix in ('# identify ', '# identify_wave '):
                            if payload.startswith(prefix.encode()):
                                block_metadata[prefix] = payload.decode().strip()
                        if len(block_metadata) == 2:
                            schedule = block_schedule(block_metadata['# identify '], block_metadata['# identify_wave '], profile)
                            blocks_verified = True
                    if kind == META and payload.startswith(b'# rate_filter '):
                        fields=dict(v.split('=',1) for v in payload.decode().split() if '=' in v)
                        announce(payload.decode().strip())
                        filter_metadata_mode = int(fields['mode'])
                        if requested_mode is not None:
                            if fields.get('mode')!=str(requested_mode):
                                raise ValueError('Rate filter metadata does not match requested mode')
                            filter_verified=True
                    if kind == META and payload.startswith(b'# dynamic '):
                        dynamic_info = validate_metadata(payload.decode())
                        announce(payload.decode().strip())
                        if requested_dynamic is not None:
                            if dynamic_info['mode'] != requested_dynamic:
                                raise ValueError('Dynamic feedback metadata does not match requested mode')
                            dynamic_verified = True
                    if kind not in (0, REPLY):
                        continue
                    text = payload.decode("ascii", errors="replace").strip()
                    reply_match = re.match(r'# R id=(\d+) ', text)
                    if (moving and reply_match and int(reply_match[1]) in rear_requests and
                            ('rear=1' in text.split() or 'result=error' in text.split())):
                        request = int(reply_match[1])
                        entry = rear_requests[request]
                        fields = dict(v.split('=', 1) for v in text.split() if '=' in v)
                        entry['replies'].append(text)
                        if fields.get('result') == 'error':
                            entry['state'] = 'rejected'
                        elif fields.get('result') == 'ok' and entry['state'] != 'rejected':
                            if entry['command'] != 'rear diag' or diag_complete(entry['replies']):
                                entry['state'] = 'acknowledged'
                        entry['reply'] = text
                        rear_log('reply', request, command=entry['command'], state=entry['state'], reply=text)
                        announce(text)
                        if fields.get('result') == 'ok' and fields.get('accepted') == '1':
                            announce('Rear request accepted; use rear status and recorded actual rpm to confirm the resulting state.')
                        continue
                    if any(text.startswith(f"# R id={i} ") for i in range(8990,9000)):
                        fields=dict(v.split('=',1) for v in text.split() if '=' in v)
                        request = int(fields['id'])
                        if configuration_index >= len(configuration) or configuration[configuration_index][0] != request:
                            raise ValueError('Unexpected configuration acknowledgement: '+text)
                        if fields.get('result')!='ok':
                            raise ValueError('Parameter configuration rejected: '+text)
                        configuration_index += 1
                        configure_next()
                    elif text.startswith("# R id=9000 "):
                        if configuration_index != len(configuration):
                            raise ValueError('Configuration acknowledgement arrived out of order')
                        if "result=ok" not in text:
                            raise ValueError("Configure rejected; stop balance before configuring: " + text)
                        if config_ok:
                            raise ValueError("Duplicate configuration acknowledgement")
                        config_ok = True
                        send(9001, "ident record moving" if moving else "ident record")
                    elif text.startswith("# R id=9001 "):
                        if "result=ok" not in text or not any(f'sample_schema={s}' in text.split() for s in (2,3,4,5,6,7,8)):
                            raise ValueError("Identification recording rejected or wrong schema: " + text)
                        record_schema = int(dict(v.split('=',1) for v in text.split() if '=' in v)['sample_schema'])
                        if moving and 'moving=1' not in text.split():
                            raise ValueError('Firmware did not acknowledge moving capture')
                        record_ack = True
                    elif moving and text.startswith('# R id=') and 'marker=' in text:
                        announce(text)
                    elif text.startswith("# R id=9003 "):
                        announce(text)
                        if "result=error" in text:
                            start_requested = False  # another explicit user action is required
                            hint = rejection_hint(text, decoder.last_sample)
                            if hint:
                                announce(hint)
                    elif text.startswith(("# R id=9002 ", "# R id=9004 ")):
                        announce(text)
                if decoder.begin and decoder.begin['schema'] not in (2,3,4,5,6,7,8):
                    raise ValueError("Expected identification sample schema 2/3/4/5/6/7/8")
                if decoder.begin and record_ack and decoder.begin['schema'] != record_schema:
                    raise ValueError('ACK/BEGIN schema mismatch')
                if decoder.begin and dynamic_info is not None:
                    active = dynamic_info['mode'] != 0
                    if decoder.begin['schema'] not in (5,6,7,8) and active != (decoder.begin['schema'] == 4):
                        raise ValueError('Dynamic mode/schema mismatch')
                    if active and filter_metadata_mode is not None and filter_metadata_mode != 2:
                        raise ValueError('Dynamic feedback requires active LP8 metadata')
                sample = decoder.last_sample
                if sample and dynamic_info and dynamic_info['mode'] and decoder.begin['schema'] in (4,5,6,7) and sample['flags'] & 128 and not sample['dynamic_flags'] & 1:
                    raise ValueError('Balance sample has invalid dynamic state')
                if sample and decoder.begin['schema']==8 and sample['flags'] & 128:
                    mode = decoder.config.values.get('lqr.mode')
                    if not sample['lqr_flags'] & 1 or bool(sample['lqr_flags'] & 4) != (mode==2):
                        raise ValueError('Balance sample has invalid LQR state/mode')
                if sample and profile >= 17 and sample['ident_profile'] != profile:
                    raise ValueError('Recorded profile does not match requested profile')
                if sample and profile >= 17 and sample['run_id'] and sample['ident_phase'] in (2, 3, 4):
                    current_block = block_name(sample['ident_tick'], schedule)
                    if current_block != previous_block:
                        block = next((b for b in schedule['blocks'] if b['name']==current_block), {}) if schedule else {}
                        tone = f", {block['tone_peak_nm']*1000:g} mNm, phase {block['phase']}" if 'phase' in block else ''
                        announce(f"Block={current_block}{tone}, identification time={sample['ident_tick']*.002:.3f}s")
                        previous_block = current_block
                if sample and sample['ident_phase'] != phase:
                    phase = sample['ident_phase']
                    announce(f"Identification phase={phase}, reason={sample['ident_reason']}, run={sample['run_id']}")
                # Firmware sends ACK, BEGIN and every metadata line before the
                # first sample. Missing startup information cannot arrive later
                # in this stream. Never bypass the check or invent lost headers.
                if sample and stopping is None and missing_startup():
                    startup_error = "Capture startup incomplete; missing: " + ", ".join(missing_startup())
                    announce(startup_error + ". No injection was started. Stopping and draining recording; retry with a new filename.")
                    stop()
                if (sample and sample['ident_phase'] == 1 and stopping is None and
                        not missing_startup() and not ready_announced):
                    ready_announced = True
                    if baseline:
                        announce("Recording ready: baseline only, ACK, BEGIN and metadata verified. Start balance using its controls; Enter cannot inject. q ends recording, balance continues.")
                        if moving:
                            if ground_stop is None:
                                announce(MOVING_HELP)
                            else:
                                announce('手动启动平衡，稳定后输入 g 并回车，执行一次落地试验。rear stop 可提前停后轮。')
                    else:
                        announce("Recording ready: ACK, BEGIN and all metadata verified. Start balance using its controls, then s/Enter here to request injection.")
                        announce("Capture readiness does not confirm vehicle readiness. Current firmware requires stable BALANCE and abs(wheel_rpm) < 500 to start.")
                    if on_progress is not None and progress_interval:
                        report_progress(clock())
                if sample and sample['ident_phase'] in (5, 6):
                    if terminal_at is None:
                        terminal_at = clock()
                    if stopping is None and clock()-terminal_at >= .5:
                        stop()
                if decoder.end is not None:
                    if startup_error is not None:
                        raise ValueError(startup_error + "; capture drained, retry with a new filename")
                    if expected_config is not None and (not decoder.config.header or
                            not decoder.config.complete() or decoder.config.bits != expected_config.bits):
                        raise ValueError('Capture configuration mismatch after readback')
                    if on_progress is not None and progress_interval:
                        report_progress(clock())
                    return total
                if now-last_flush >= 1:
                    raw.flush(); csv_file.flush(); last_flush = now
                    for file in (motion_file, slow_file, event_file, bias_file, periodic_file, momentum_file, equilibrium_file, fast_file):
                        if file is not None: file.flush()
                if moving and on_progress is None and now-last_quality >= 10:
                    q = decoder.quality()
                    denom = decoder.samples + decoder.sample_tick_gaps
                    announce(f"Capture: samples={decoder.samples}, observed tick gaps="
                             f"{100*decoder.sample_tick_gaps/max(1,denom):.3f}%, "
                             f"CRC={q['crc_errors']}, motion={decoder.auxiliary.counts[6]}, "
                             f"slow={decoder.auxiliary.counts[7]}, max gap={q['max_sample_gap_ms']} ms")
                    last_quality = now
            except KeyboardInterrupt:
                if stopping is not None:
                    raise
                announce("Cancelling injection and draining capture; balance is unchanged.")
                stop()
    finally:
        # Best effort only; board heartbeat and finite duration remain independent.
        if decoder.end is None:
            for request, command in ((9004, "ident abort"), (9002, "capture stop")):
                try:
                    send(request, command)
                except OSError:
                    pass
        raw.flush(); csv_file.flush()
        for file in (motion_file, slow_file, event_file, bias_file, periodic_file, momentum_file, equilibrium_file, fast_file):
            if file is not None: file.flush()
        result = decoder.quality()
        if moving:
            for request, entry in rear_requests.items():
                if entry['state'] == 'pending':
                    entry['state'] = 'unconfirmed'
                    rear_log('capture_ended_without_reply', request, command=entry['command'])
                    announce(f'Rear command {request}: recording ended without a reply; execution unconfirmed.')
            result['rear_commands'] = [dict(request_id=request, **entry) for request, entry in rear_requests.items()]
        result['missing_metadata'] = [prefix.decode('ascii').strip() for prefix in decoder.missing_metadata()]
        result['identification_startup_error'] = startup_error
        result['identification_last_sample'] = decoder.last_sample
        result['identification_completed'] = bool(decoder.last_sample and
            decoder.last_sample['ident_phase'] == 5 and decoder.last_sample['ident_reason'] == 0)
        json.dump(result, quality, indent=2)
        quality.write("\n"); quality.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("output", type=Path)
    parser.add_argument("--profile", type=int, choices=range(1, 23), default=1,
                        help="11/12: three-tone; 13..16: dual-tone; 17/18: .55/.7 Hz phase blocks AB; 19/20: BA; 21: .55 Hz 6/18 mNm amplitude comparison; 22: .7 Hz 18 mNm AB")
    parser.add_argument('--rate-filter',choices=['off','shadow','on'],help='Set stopped vehicle filter mode before capture (new firmware only)')
    parser.add_argument('--dynamic',choices=['off','shadow','on'],help='Set dynamic execution mode, preserving coefficients; shadow/on also select LP8 on; STOP required')
    parser.add_argument('--observer',choices=['off','shadow','on'],help='Set gyro-predict angle observer mode; shadow logs only, on feeds estimated angle; STOP required')
    parser.add_argument('--baseline',action='store_true',help='Record without injection; Enter cannot start identification')
    parser.add_argument("--seconds", type=float, help='Recorder lifetime from startup; default 600 for profile 21, otherwise 240')
    parser.add_argument("--baud", type=int, default=921600)
    args = parser.parse_args()
    if args.seconds is None:
        args.seconds = 600 if args.profile == 21 else 240
    if not 0 < args.seconds < 3600 or args.baud <= 0 or args.output.suffix.lower() != '.csv':
        parser.error("Use a new .csv path, duration 0..3600 seconds, positive baud")
    import serial
    actions = queue.Queue()
    def keyboard():
        while True:
            try:
                actions.put(input())
            except (EOFError, KeyboardInterrupt):
                actions.put('q')
                return
    try:
        paths = [args.output, args.output.with_suffix('.bin'), args.output.with_suffix('.quality.json')]
        for path in paths:
            if path.exists():
                raise FileExistsError(path)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with ExitStack() as stack:
            csv_file = stack.enter_context(paths[0].open('xb'))
            raw = stack.enter_context(paths[1].open('xb'))
            quality = stack.enter_context(paths[2].open('x', encoding='utf-8'))
            port = serial.Serial()
            port.port, port.baudrate = args.port, args.baud
            port.timeout, port.write_timeout = .05, 1
            port.dtr = port.rts = False
            port.open(); stack.callback(port.close)
            try:
                port.set_buffer_size(rx_size=65536, tx_size=4096)
            except (AttributeError, NotImplementedError, OSError):
                pass
            threading.Thread(target=keyboard, daemon=True).start()
            print("Vehicle must be STOP for configuration. This program never starts the motor.")
            if args.profile == 21:
                print("Amplitude blocks: 0.55 Hz, 6-A -> 18-A -> 18-B -> 6-B mNm; 348 s after accepted start. Default --seconds 600, counted from recorder startup.")
            elif args.profile >= 17:
                print(f"Phase blocks: {0.55 if args.profile in (17,19) else 0.7} Hz, {'BA' if args.profile in (19,20) else 'AB'}, {18 if args.profile==22 else 6} mNm, 184 s after accepted start. Recommended --seconds 360.")
            elif args.profile >= 13:
                print(f"Dual tone: 0.55 + {1.6 if args.profile in (13,15) else 2.2} Hz; 6+{9 if args.profile>=15 else 6} mNm; 152 s after Enter.")
            elif args.profile >= 11:
                print("Profile 11/12: 0.55, 0.7, 3 Hz; 0.006 Nm per tone; 0.018 Nm total peak bound; six cycles, 152 s after Enter.")
            elif args.profile >= 9:
                print("Profile 9/10: 3x profile 7/8 waveform, total peak bound 0.03 Nm. Enter is still required to start injection.")
            record(port, raw, csv_file, quality, profile=args.profile,
                   actions=actions, seconds=args.seconds,rate_filter=args.rate_filter,baseline=args.baseline,dynamic=args.dynamic,observer=args.observer)
        print(f"Saved {args.output}. Injection ended; use existing controls to stop balance.")
    except (OSError, ValueError, KeyboardInterrupt) as exc:
        parser.exit(1, f"Recording interrupted: {exc}. Board heartbeat cancels injection; balance may still run.\n")


if __name__ == '__main__':
    main()
