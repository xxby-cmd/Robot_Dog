#!/usr/bin/env python3
"""Change only the observer camera, never the robot or physics state."""
import subprocess
import time

def request(service, kind, payload):
    result = subprocess.run(['gz', 'service', '-s', service, '--reqtype', kind,
                             '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', payload],
                            capture_output=True, text=True, timeout=8)
    if result.returncode or 'true' not in result.stdout:
        raise RuntimeError(f'{service}: {result.stdout} {result.stderr}')

def stop_following():
    # Harmonic's deprecated follow service accepts an empty target; then
    # publish NONE to keep the public tracking state consistent.
    request('/gui/follow','gz.msgs.StringMsg','data: ""')
    result=subprocess.run(['gz','topic','-t','/gui/track','-m','gz.msgs.CameraTrack',
                           '-p','track_mode: NONE'],capture_output=True,text=True,timeout=8)
    if result.returncode:raise RuntimeError(result.stderr or result.stdout)

def center_robot():
    stop_following()
    request('/gui/move_to','gz.msgs.StringMsg','data: "go2"')

if __name__ == '__main__':
    center_robot()
    print('Camera centered once; continuous follow is disabled')
