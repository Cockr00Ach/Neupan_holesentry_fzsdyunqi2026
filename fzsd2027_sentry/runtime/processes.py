#!/usr/bin/env python3
"""Track exact child PIDs; never kill programs by a global name pattern."""
import argparse
import json
import os
from pathlib import Path
import signal
import time

ROOT=Path(__file__).resolve().parents[1]
STATE=ROOT/'run'
BOOT=Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def process(pid):
    try:
        stat=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return {'pid':int(pid),'ppid':int(stat[1]),'started':stat[19],'boot_id':BOOT,
                'command':Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')}
    except (OSError,IndexError,ValueError):
        return None


def record(kind,pid):
    item=process(pid)
    if item:
        STATE.mkdir(exist_ok=True)
        with (STATE/f'{kind}.pids.jsonl').open('a') as stream:
            stream.write(json.dumps(item)+'\n')


def living(kind):
    path=STATE/f'{kind}.pids.jsonl'
    if not path.exists():
        return []
    found=[]
    for line in path.read_text().splitlines():
        try:
            item=json.loads(line);current=process(item['pid'])
            if current and item.get('boot_id')==BOOT and current['started']==item['started']:
                found.append(current)
        except (ValueError,KeyError):
            continue
    return found


def stop(kind):
    owned={p['pid']:p for p in living(kind)}
    # Include launch-owned children before terminating their parent. Identity
    # is checked again before each signal to guard against PID reuse.
    all_processes={p['pid']:p for path in Path('/proc').iterdir()
                   if path.name.isdigit() and (p:=process(int(path.name))) is not None}
    changed=True
    while changed:
        changed=False
        for pid,item in all_processes.items():
            if pid not in owned and item['ppid'] in owned:
                owned[pid]=item;changed=True
    for sig,seconds in [(signal.SIGINT,1.),(signal.SIGTERM,1.),(signal.SIGKILL,.1)]:
        for pid,item in reversed(list(owned.items())):
            current=process(pid)
            if current and current['started']==item['started'] and pid!=os.getpid():
                try: os.kill(pid,sig)
                except ProcessLookupError: pass
        if owned: time.sleep(seconds)
    (STATE/f'{kind}.pids.jsonl').unlink(missing_ok=True)
    return len(owned)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['record','list','stop'])
    parser.add_argument('--kind',choices=['sim','robot','web','sensors'],required=True)
    parser.add_argument('--pid',type=int)
    args=parser.parse_args()
    if args.action=='record':record(args.kind,args.pid)
    elif args.action=='list':print(json.dumps(living(args.kind),indent=2))
    else:print(f'Stopped {stop(args.kind)} owned {args.kind} processes')


if __name__=='__main__':main()

