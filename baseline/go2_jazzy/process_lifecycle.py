"""Bounded shutdown of an explicitly owned Linux process tree, with PID identity checks."""
import os
from pathlib import Path
import signal
import shlex
import time


def snapshot():
    result={}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():continue
        try:
            stat=(path/'stat').read_text().rsplit(')',1)[1].split()
            args=(path/'cmdline').read_bytes().split(bytes([0]))
            if stat[0]!='Z':result[int(path.name)]={'parent':int(stat[1]),'args':args,'start':stat[19]}
        except (OSError,IndexError,ValueError):pass
    return result


def same_process(pid,identity):
    try:
        path=Path('/proc')/str(pid)
        stat=(path/'stat').read_text().rsplit(')',1)[1].split()
        if stat[0]=='Z' or stat[19]!=identity['start']:return False
        if (path/'cmdline').read_bytes().split(bytes([0]))!=identity['args']:
            # Exit may empty cmdline after the first stat read. Recheck the
            # start/state before treating this as a live exec/identity change.
            stat=(path/'stat').read_text().rsplit(')',1)[1].split()
            if stat[0]=='Z' or stat[19]!=identity['start']:return False
            raise RuntimeError('Owned process changed command line; source preserved: '+str(pid))
        return True
    except (FileNotFoundError,ProcessLookupError):return False
    except (OSError,IndexError) as error:raise RuntimeError('Cannot confirm owned process identity: '+str(pid)) from error


def project_gazebo(args,world,gui):
    if not args:return False
    try:
        words=shlex.split(args[0].decode()) if args[0].startswith(b'gz sim ') else [a.decode() for a in args if a]
    except (ValueError,UnicodeError):return False
    if words[:2]!=['gz','sim']:return False
    return world in words or any(word=='--gui-config' and i+1<len(words) and words[i+1]==gui
                                 for i,word in enumerate(words))


def descendants(processes,roots):
    result=set(roots)&processes.keys()
    while True:
        children={pid for pid,item in processes.items() if item['parent'] in result}
        if children<=result:return result
        result.update(children)


def stop_processes(processes,pids,grace=25):
    targets={pid:processes[pid] for pid in pids if pid in processes}
    for kind,budget in [(signal.SIGINT,grace),(signal.SIGTERM,5),(signal.SIGKILL,3)]:
        active=[pid for pid,item in targets.items() if same_process(pid,item)]
        if not active:return
        for pid in active:
            try:
                if same_process(pid,targets[pid]):os.kill(pid,kind)
            except ProcessLookupError:pass
        deadline=time.monotonic()+budget
        while time.monotonic()<deadline:
            if not any(same_process(pid,item) for pid,item in targets.items()):return
            time.sleep(.1)
    remaining=[pid for pid,item in targets.items() if same_process(pid,item)]
    if remaining:raise RuntimeError('Owned processes did not stop: '+str(remaining))


def stop_tree(process,grace=25):
    identities=snapshot()
    stop_processes(identities,descendants(identities,{process.pid}),grace)
    process.wait(timeout=3)
