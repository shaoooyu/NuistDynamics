"""Record continuous csv/bin telemetry; never starts/stops the motor."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time


def cancel_output(port, clock=time.monotonic):
    """Explicit recovery: discard old output until the board acknowledges cancel."""
    port.write(b"@9000 output cancel\n")
    deadline = clock() + 10
    from debug_binary import WireDecoder, REPLY, END
    decoder = WireDecoder()
    acknowledged = ended = text_ack = False
    while clock() < deadline:
        for kind, payload in decoder.feed(port.read(4096)):
            if kind == END:
                ended = True
            if kind not in (0, REPLY):
                continue
            line = payload.rstrip(b"\r\n")
            if line == b"# R id=9000 result=ok":
                acknowledged = True
                text_ack = kind == 0
            if line.startswith(b"# R id=9000 result=error"):
                raise ValueError("Cancel rejected: " + line.decode("ascii", errors="replace"))
        if acknowledged and (text_ack or ended):
            return
    raise TimeoutError("No output cancel acknowledgement within 10 seconds; new capture was not started")


def record(port, file, *, rate=500, seconds=0, cancel_existing=False, clock=time.monotonic,
           format="csv", raw_file=None, quality_file=None, dynamic=None, rate_filter=None, observer=None):
    """Write raw bytes promptly; Ctrl+C requests a graceful capture stop."""
    if rate not in (100, 250, 500):
        raise ValueError("Rate must be 100, 250, or 500 Hz")
    if format not in ("csv", "bin"):
        raise ValueError("Format must be csv or bin")
    if format == "bin" and raw_file is None:
        raise ValueError("Binary capture requires a raw output file")
    if cancel_existing:
        cancel_output(port, clock)
    expected_config=None
    if any(x is not None for x in (dynamic,rate_filter,observer)):
        from config_contract import configure_port
        expected_config=configure_port(port,dynamic=dynamic,rate_filter=rate_filter,observer=observer,clock=clock)
    if format == "bin":
        return record_binary(port, raw_file, file, quality_file, rate=rate,
                             seconds=seconds, clock=clock,expected_config=expected_config)
    command = f"capture stream {rate}".encode("ascii")
    port.write(b"@9001 " + command + b"\n")
    pending = bytearray()
    began = last_rx = last_flush = clock()
    started = stopping = None
    from config_contract import ConfigMetadata
    config=ConfigMetadata()
    footer = False
    total = 0
    try:
        while True:
            try:
                now = clock()
                if started is not None and seconds and now - started >= seconds and stopping is None:
                    port.write(b"@9002 capture stop\n")
                    stopping = now
                if stopping is not None and now - stopping > 30:
                    raise TimeoutError("Capture did not finish draining within 30 seconds")
                if started is None and now - began > 10:
                    raise TimeoutError("No stream header within 10 seconds")
                if now - last_rx > 30:
                    raise TimeoutError("No serial data for 30 seconds")
                # Drain bytes already queued immediately, rather than waiting
                # for 4096 bytes or the full read timeout on every iteration.
                data = port.read(min(4096, max(1, getattr(port, "in_waiting", 0))))
                if not data:
                    continue
                file.write(data)
                total += len(data)
                last_rx = clock()
                if last_rx - last_flush >= 1:
                    file.flush()
                    last_flush = last_rx
                pending.extend(data)
                while b"\n" in pending:
                    line, _, rest = pending.partition(b"\n")
                    pending = bytearray(rest)
                    line = line.rstrip(b"\r")
                    config.feed(line.decode("ascii",errors="replace"))
                    if line.startswith(b"# R id=9001 result=error"):
                        message = line.decode("ascii", errors="replace")
                        if b"code=OUTPUT_BUSY" in line:
                            message += "; to discard old output and restart, use --cancel-output with a new output filename"
                        raise ValueError(message)
                    if line.startswith(b"# R id=9002 result=error"):
                        raise ValueError("Stop rejected: " + line.decode("ascii", errors="replace"))
                    if line.startswith(b"# debug_stream_v1 "):
                        if started is not None:
                            raise ValueError("Unexpected second stream header")
                        started = clock()
                    elif line.startswith(b"# stream_end "):
                        footer = True
                    elif started is not None and line in (b"# end", b"# R id=9001 result=end"):
                        if not footer:
                            print("Stream totals missing; analyzing received samples with unknown final loss count.")
                        if not config.complete(): raise ValueError("Incomplete capture configuration metadata")
                        if expected_config and (not config.header or config.header["id"]!=expected_config.header["id"]): raise ValueError("Capture config changed after readback")
                        file.flush()
                        return total
                if len(pending) > 4096:
                    print("Discarding oversized fragment from marker parser; raw bytes remain in the file.")
                    pending.clear()
            except KeyboardInterrupt:
                if stopping is not None:
                    raise
                port.write(b"@9002 capture stop\n")
                stopping = clock()
                print("Stopping capture; draining buffered rows (Ctrl+C again aborts).")
    except BaseException:
        if started is not None and stopping is None:
            try:
                port.write(b"@9002 capture stop\n")
            except OSError:
                pass
        raise
    finally:
        file.flush()


def record_binary(port, raw_file, csv_file, quality_file, *, rate, seconds, clock, expected_config=None):
    from debug_binary import CaptureDecoder, BEGIN, REPLY, END
    decoder = CaptureDecoder(csv_file, expected_id=9001)
    began = last_rx = last_flush = clock()
    started = stopping = None
    accepted = False
    stop_acknowledged = False
    stop_attempts = 0
    last_stop = None
    stop_elapsed = None
    status_id = 9003
    last_status = None
    status_attempts = 0
    stopped_status = None
    outcome, error = "running", None
    max_in_waiting = 0
    total = 0

    def request_stop(now):
        nonlocal stopping, last_stop, stop_attempts, stop_elapsed
        # First request preserves the existing protocol. A retry starts with
        # newline to recover a truncated command / RX_LOSS discard state.
        port.write((b"\n" if stop_attempts else b"") + b"@9002 capture stop\n")
        stop_attempts += 1
        last_stop = now
        if stopping is None:
            stopping = now
            stop_elapsed = now - began
            print("Stopping capture; waiting for binary END (up to 30 seconds).")

    port.write(f"@9001 capture stream {rate} bin\n".encode("ascii"))
    try:
        while True:
            try:
                now = clock()
                if started is not None and seconds and now - started >= seconds and stopping is None:
                    request_stop(now)
                if stopping is not None and now - stopping > 30:
                    raise TimeoutError("Binary capture did not finish draining within 30 seconds")
                if stopping is not None and not stop_acknowledged and now - last_stop >= 1:
                    request_stop(now)
                if stopping is not None and now - stopping >= 1 and (last_status is None or now - last_status >= 1):
                    # END is not retransmitted by the board. Confirm a completed
                    # drain explicitly, even when the stop ACK arrived already.
                    decoder.wire.expect_text_reply(status_id)
                    port.write(f"\n@{status_id} capture status\n".encode("ascii"))
                    last_status = now
                    status_attempts += 1
                if started is None and now - began > 10:
                    raise TimeoutError("No binary BEGIN within 10 seconds")
                if now - last_rx > 30:
                    raise TimeoutError("No serial data for 30 seconds")
                waiting = getattr(port, "in_waiting", 0)
                max_in_waiting = max(max_in_waiting, waiting)
                data = port.read(min(4096, max(1, waiting)))
                if not data:
                    continue
                raw_file.write(data)  # Preserve even data which the decoder rejects.
                total += len(data)
                last_rx = clock()
                for kind, payload in decoder.feed(data):
                    if kind in (0, REPLY):
                        if (stopping is not None and status_attempts and decoder.end is None and
                                payload.startswith(f"# R id={status_id} ".encode("ascii"))):
                            try:
                                status = dict(token.split("=", 1) for token in payload.decode("ascii").split()[2:])
                                counters = {key: int(status[key]) for key in ("samples", "capacity", "queued", "dropped")}
                                done = (status.get("result") == "ok" and status.get("state") == "done" and
                                        counters["queued"] == 0 and counters["capacity"] > 0 and
                                        counters["samples"] >= decoder.samples and
                                        all(0 <= value <= 0xffffffff for value in counters.values()))
                            except (ValueError, KeyError, UnicodeError):
                                done = False
                            if done:
                                stopped_status = dict(state="done", **counters)
                                outcome = "stopped_without_end"
                                csv_file.write(b"# R id=9001 result=partial reason=END_MISSING state=done\r\n")
                                print("Capture stopped (state=done), but binary END was lost. "
                                      "Saved partial data; final END statistics are unavailable.")
                                print("Binary data quality: " + json.dumps(decoder.quality()))
                                return total
                        if payload.startswith(b"# R id=9001 result=error"):
                            raise ValueError(payload.decode("ascii").strip() + "; use --cancel-output with a new filename if needed")
                        if payload.startswith(b"# R id=9002 result=error"):
                            raise ValueError("Stop rejected: " + payload.decode("ascii").strip())
                        if payload.startswith(b"# R id=9002 result=ok"):
                            stop_acknowledged = True
                        if payload.startswith(b"# R id=9001 result=ok"):
                            accepted = True
                        if payload.startswith(b"# R id=9001 result=cancelled") and started is None:
                            raise ValueError("Capture cancelled before binary BEGIN")
                    elif kind == BEGIN:
                        started = clock()
                        accepted = True
                    elif kind == END:
                        if decoder.end["reason"]:
                            raise ValueError("Binary capture cancelled; partial files preserved")
                        if expected_config and (not decoder.config.complete() or not decoder.config.header or decoder.config.header["id"]!=expected_config.header["id"]): raise ValueError("Capture configuration mismatch after readback")
                        outcome = "end_received"
                        print("Binary data quality: " + json.dumps(decoder.quality()))
                        return total
                if last_rx - last_flush >= 1:
                    raw_file.flush()
                    csv_file.flush()
                    last_flush = last_rx
            except KeyboardInterrupt:
                if stopping is not None:
                    raise
                request_stop(clock())
                print("Stopping capture; draining binary frames (Ctrl+C again aborts).")
    except BaseException as exc:
        outcome = "interrupted" if isinstance(exc, KeyboardInterrupt) else "error"
        error = f"{type(exc).__name__}: {exc}"
        owned = accepted or (decoder.begin is not None and decoder.begin["id"] == 9001)
        if owned and stopping is None and decoder.end is None:
            try:
                request_stop(clock())
            except OSError:
                pass
        raise
    finally:
        raw_file.flush()
        csv_file.flush()
        if quality_file is not None:
            result = decoder.quality()
            result["host"] = dict(outcome=outcome, error=error,
                elapsed_s=clock()-began, last_rx_elapsed_s=last_rx-began,
                received_bytes=total, max_in_waiting=max_in_waiting,
                stop_requested_elapsed_s=stop_elapsed, stop_attempts=stop_attempts,
                stop_acknowledged=stop_acknowledged, status_attempts=status_attempts,
                stopped_status=stopped_status)
            json.dump(result, quality_file, indent=2)
            quality_file.write("\n")
            quality_file.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="For example COM5")
    parser.add_argument("output", type=Path,
                        help="New output file, normally experiments/<batch>/raw/run_001.csv; parent directories are created, existing files are never overwritten")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--seconds", type=float, default=0, help="0: until Ctrl+C; otherwise stop after this many seconds")
    parser.add_argument("--rate", type=int, choices=(100, 250, 500), default=500,
                        help="Continuous sample rate in Hz (default: 500)")
    parser.add_argument("--format", choices=("csv", "bin"), default="csv",
                        help="Wire format; bin writes output.csv plus sibling .bin and .quality.json")
    parser.add_argument("--cancel-output", action="store_true",
                        help="Cancel previous output/continuous capture and discard its pending rows before starting; does not stop the motor")
    parser.add_argument('--dynamic',choices=['off','shadow','on'])
    parser.add_argument('--rate-filter',choices=['off','shadow','on'])
    parser.add_argument('--observer',choices=['off','shadow','on'])
    args = parser.parse_args()
    if not 0 <= args.seconds < float("inf") or args.baud <= 0:
        parser.error("Invalid duration or baud rate")
    if args.format == "bin" and args.output.suffix.lower() != ".csv":
        parser.error("Use a .csv output path with --format bin; the .bin file is created alongside it")
    try:
        import serial
    except ImportError:
        parser.exit(1, "Install pyserial first: python -m pip install pyserial\n")
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        # Set modem-line states before opening to avoid deliberately resetting a board.
        with ExitStack() as stack:
            paths = [args.output]
            if args.format == "bin":
                paths += [args.output.with_suffix(".bin"), args.output.with_suffix(".quality.json")]
            for path in paths:
                if path.exists():
                    raise FileExistsError(path)
            file = stack.enter_context(args.output.open("xb"))
            raw_file = quality_file = None
            if args.format == "bin":
                raw_file = stack.enter_context(paths[1].open("xb"))
                quality_file = stack.enter_context(paths[2].open("x", encoding="utf-8"))
            port = serial.Serial()
            port.port, port.baudrate = args.port, args.baud
            port.timeout, port.write_timeout = 0.1, 2
            port.dtr = port.rts = False
            port.open()
            try:
                try:
                    port.set_buffer_size(rx_size=65536, tx_size=4096)
                except (AttributeError, NotImplementedError, OSError):
                    pass  # Platform/adapter may not support resizing OS buffers.
                print(f"Recording to {args.output}; Ctrl+C stops capture, not the bicycle.")
                size = record(port, file, rate=args.rate, seconds=args.seconds,
                              cancel_existing=args.cancel_output, format=args.format,
                              raw_file=raw_file, quality_file=quality_file,dynamic=args.dynamic,rate_filter=args.rate_filter,observer=args.observer)
            finally:
                port.close()
        # A received end marker proves framing completion, not intact delivery.
        # Bad samples are counted and excluded; display the data-quality summary.
        from analyze_debug import analyze_all
        try:
            with args.output.open(encoding="utf-8-sig", errors="replace") as source:
                analyze_all(source)
        except (ValueError, KeyError) as exc:
            parser.exit(1, f"Saved {size} bytes, but capture validation failed: {exc}\n"
                        f"Raw file preserved: {args.output}. Recording format/configuration needs inspection.\n")
        print(f"Saved {size} bytes; analysis finished (see data-quality summary above). Analyze again with: python tools/analyze_debug.py {args.output}")
    except (OSError, ValueError, KeyboardInterrupt) as exc:
        parser.exit(1, f"Recording interrupted: {exc}. Saved file may be incomplete; motor state is unchanged by this tool.\n")


if __name__ == "__main__":
    main()
