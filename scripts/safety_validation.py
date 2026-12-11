#!/usr/bin/env python3
"""Exercise cancellation and camera loss through the public mission interfaces."""
import json,os,signal,subprocess,time
from pathlib import Path
workspace = Path(__file__).resolve().parents[1]
import rclpy
from std_msgs.msg import String
from optical_validation import OpticalValidation
rclpy.init();node=OpticalValidation();results=[]
try:
    node.wait(lambda:bool(node.status),30)
    node.settings.publish(__import__('std_msgs.msg',fromlist=['Float64MultiArray']).Float64MultiArray(data=[4.,0.,0.]))
    from geometry_msgs.msg import PoseStamped
    goal=PoseStamped();goal.header.frame_id='map';goal.pose.position.x=16.;goal.pose.position.y=4.;goal.pose.orientation.w=1.
    command=node.create_publisher(String,'/auv/task_command',10)
    node.pause(1);node.goals.publish(goal)
    node.wait(lambda:node.status['state']=='NAVIGATING',30)
    command.publish(String(data='cancel'))
    node.wait(lambda:node.status['state']=='CANCELED',15)
    results.append({'case':'cancel','passed':True,'status':dict(node.status)})
    node.goals.publish(goal);node.wait(lambda:node.status['state']=='NAVIGATING',30)
    rows=subprocess.check_output(['ps','-eo','pid=,args='],text=True).splitlines()
    pid=next(int(row.split()[0]) for row in rows if row.strip().split(None,1)[1].startswith(f'/usr/bin/python3 {workspace}/install/coastal_auv/lib/coastal_auv/perception '))
    os.kill(pid,signal.SIGSTOP)
    try:
        node.wait(lambda:node.status['state']=='FAILED',20)
        results.append({'case':'camera_timeout','passed':'feedback timeout' in node.status['detail'],'status':dict(node.status)})
    finally:os.kill(pid,signal.SIGCONT)
    node.pause(3)
    command.publish(String(data='cancel'))
    (Path(__file__).resolve().parents[1]/'results/safety_validation.json').write_text(json.dumps(results,indent=2))
    print(json.dumps(results),flush=True)
finally:
    node.destroy_node();rclpy.shutdown()
