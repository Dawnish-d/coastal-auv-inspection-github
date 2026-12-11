#!/usr/bin/env python3
"""Stop this project and its children, leaving other ROS experiments alone."""
import os
from pathlib import Path
workspace = Path(__file__).resolve().parents[1]
import signal
import subprocess
import time
rows=[]
for line in subprocess.check_output(['ps','-eo','pid=,ppid=,args='],text=True).splitlines():
    pid,parent,args=line.strip().split(None,2)
    rows.append((int(pid),int(parent),args))
roots={pid for pid,parent,args in rows if args.startswith('/usr/bin/python3 /opt/ros/humble/bin/ros2 launch coastal_auv inspection.launch.py')}
roots.update(pid for pid,parent,args in rows if args.startswith(f'/usr/bin/python3 {workspace}/install/coastal_auv/lib/coastal_auv/') or (f'rviz2 -d {workspace}/' in args and args.startswith('/opt/ros/humble/lib/rviz2/rviz2')))
pids=set(roots)
while True:
    children={pid for pid,parent,args in rows if parent in pids}
    if children<=pids:break
    pids|=children
for sig,delay in [(signal.SIGINT,4),(signal.SIGTERM,3),(signal.SIGKILL,0)]:
    for pid in sorted(pids,reverse=True):
        try:os.kill(pid,sig)
        except ProcessLookupError:pass
    time.sleep(delay)
print('Stopped project process tree',sorted(pids))
