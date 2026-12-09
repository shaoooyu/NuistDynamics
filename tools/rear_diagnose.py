"""Read rear status/first-stop diagnostics without changing configuration or motion."""
import argparse
import json
from pathlib import Path
import time

from debug_binary import WireDecoder


def diag_complete(lines):
    fields = {}
    for line in lines:
        fields.update(token.split('=', 1) for token in line.split() if '=' in token)
    return all(key in fields for key in ('stop_valid', 'foc_fault', 'first_rpm_cmd_x10'))


def collect(port, output, *, clock=time.monotonic, announce=print):
    """Save every received reply before checking completion; never retry or clear."""
    decoder = WireDecoder()
    for request, command in ((17001, 'rear status'), (17002, 'rear diag')):
        output.write(json.dumps(dict(event='request', request_id=request, command=command))+'\n')
        output.flush()
        port.write(f'@{request} {command}\n'.encode('ascii'))
        deadline = clock()+5
        replies = []
        while clock() < deadline:
            for kind, payload in decoder.feed(port.read(4096)):
                if kind != 0:
                    raise RuntimeError('Capture is still active: use rear diag in its original window.')
                line = payload.decode('ascii', errors='replace').strip()
                output.write(json.dumps(dict(event='line', text=line))+'\n')
                output.flush()
                if not line.startswith(f'# R id={request} '):
                    continue
                announce(line)
                fields = dict(t.split('=', 1) for t in line.split() if '=' in t)
                if fields.get('result') == 'error':
                    raise RuntimeError(line)
                if fields.get('result') == 'ok' and fields.get('rear') == '1':
                    replies.append(line)
            if replies and (command == 'rear status' or diag_complete(replies)):
                break
        else:
            raise TimeoutError(f'{command}: incomplete reply; partial evidence saved, no retry.')
    return replies


def main():
    from bike import open_port, unique_path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM11')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    path = unique_path(args.out, 'rear_diagnostics', '.jsonl')
    print(f'Diagnostics: {path}')
    with path.open('x', encoding='utf-8') as output, open_port(args.port, args.baud) as port:
        collect(port, output)


if __name__ == '__main__':
    main()
