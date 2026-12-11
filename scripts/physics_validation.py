#!/usr/bin/env python3
"""Controlled contact and water-interface experiment with physical thrust."""
import json,os,signal,subprocess
from pathlib import Path
import rclpy
from std_msgs.msg import Float64MultiArray,String
from ros_gz_interfaces.msg import Contacts
from optical_validation import OpticalValidation
rclpy.init();n=OpticalValidation();feedback={};contacts=[];results=[]
n.create_subscription(String,'/auv/controller_status',lambda m:feedback.update(json.loads(m.data)),10)
n.create_subscription(Contacts,'/auv/contacts',lambda m:contacts.append(len(m.contacts)) if m.contacts else None,10)
pub=n.create_publisher(Float64MultiArray,'/auv/control_target',10)
command=n.create_publisher(String,'/auv/task_command',10)
target=[10.7,0.,4.,0.,0.,0.,0.]
timer=n.create_timer(.1,lambda:pub.publish(Float64MultiArray(data=target)))
mission=None
try:
    n.wait(lambda:bool(feedback),30)
    rows=subprocess.check_output(['ps','-eo','pid=,args='],text=True).splitlines()
    mission=next(int(row.split()[0]) for row in rows if '/lib/coastal_auv/mission --ros-args' in row)
    command.publish(String(data='cancel'));n.pause(1)
    os.kill(mission,signal.SIGINT)
    n.pause(2)
    target[0]=13.5
    n.wait(lambda:bool(contacts),90)
    results.append({'case':'physical_contact','passed':True,'xyz':feedback['xyz'],'contact_messages':len(contacts)})
    target[0],target[1]=15.,2.5
    n.wait(lambda:abs(feedback['xyz'][0]-15.)<.08 and abs(feedback['xyz'][1]-2.5)<.08,90)
    target[0]=10.7
    n.wait(lambda:abs(feedback['xyz'][0]-10.7)<.05,90)
    target[1]=0.
    n.wait(lambda:abs(feedback['xyz'][0]-10.7)<.05,90)
    target[2]=-.2
    n.wait(lambda:feedback['xyz'][2]>-.1,90)
    n.pause(12)
    results.append({'case':'water_interface','passed':-.12<feedback['xyz'][2]<.08,'requested_z':.2,'actual_z':feedback['xyz'][2],'vertical_velocity':feedback['body_velocity'][2],'thrust':feedback['thrust']})
finally:
    target[0],target[2]=10.7,4.
    try:n.wait(lambda:abs(feedback['xyz'][2]+4)<.08,90)
    finally:
        n.destroy_timer(timer)
        if mission:
            executable=Path(__file__).resolve().parents[1]/'install/coastal_auv/lib/coastal_auv/mission'
            subprocess.Popen([str(executable),'--ros-args','-p','use_sim_time:=true'],stdout=open('/tmp/coastal-mission-restored.log','w'),stderr=subprocess.STDOUT)
        command.publish(String(data='cancel'));n.pause(2)
        (Path(__file__).resolve().parents[1]/'results/physics_validation.json').write_text(json.dumps(results,indent=2))
        print(json.dumps(results),flush=True)
        n.destroy_node();rclpy.shutdown()
