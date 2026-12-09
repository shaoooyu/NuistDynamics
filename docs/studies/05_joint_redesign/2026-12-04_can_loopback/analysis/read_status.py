"""Read-only console queries; never starts, initializes or clears a motor."""
from pathlib import Path
import sys,time
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tools'))
from bike import open_port

with open_port('COM11',921600) as port:
    lines=[]
    for i,command in enumerate(['status detail','fault show','rear status','rear diag']):
        port.write(f'@{19000+i} {command}\n'.encode())
        until=time.monotonic()+2
        while time.monotonic()<until:
            line=port.readline().decode('utf8',errors='replace').strip()
            if line:lines.append(line);print(line)
    Path(__file__).with_name('status.log').write_text('\n'.join(lines)+'\n',encoding='utf8')
