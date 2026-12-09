"""Replay BIN; separate capture and transport loss. Never opens serial."""
import argparse
import json
from pathlib import Path
from debug_binary import CaptureDecoder

class NullSink:
    def write(self, data): return len(data)

def check(path):
    d=CaptureDecoder(NullSink())
    with Path(path).open('rb') as f:
        while chunk:=f.read(65536):d.feed(chunk)
    q=d.quality();end=d.end or {};begin=d.begin or {}
    sent=end.get('samples',0);lost=q['unavailable_transmitted']
    r=dict(file=str(Path(path).resolve()),schema=begin.get('schema'),
        normal_end=q['normal_end'],metadata_complete=q['metadata_complete'],
        received=q['received_samples'],mcu_dropped=end.get('dropped'),
        transport_missing=lost,transport_loss_pct=100*lost/sent if sent and lost is not None else None,
        crc_errors=q['crc_errors'],control_overruns=end.get('overruns'),
        uart_errors=end.get('uart_errors'),tx_aborts=end.get('tx_aborts'))
    r['pass']=bool(q['complete_without_loss'] and end.get('overruns')==0
        and end.get('uart_errors')==0 and end.get('tx_aborts')==0)
    return r

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('path',type=Path,help='BIN file or directory')
    args=p.parse_args()
    paths=sorted(args.path.glob('*.bin')) if args.path.is_dir() else [args.path]
    if not paths:p.error('No BIN files found')
    results=[check(path) for path in paths]
    print(json.dumps(results,ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if all(r['pass'] for r in results) else 1)

if __name__=='__main__':main()
