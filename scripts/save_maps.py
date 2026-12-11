#!/usr/bin/env python3
"""Save observed SLAM and surveyed depth projection maps with ROS metadata."""
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
rclpy.init()
node=Node('save_inspection_maps')
output=Path(__file__).resolve().parents[1]/'results/maps'
output.mkdir(parents=True,exist_ok=True)
saved=set()
def save(msg,name):
    grid=np.asarray(msg.data).reshape(msg.info.height,msg.info.width)
    pixels=np.where(grid<0,205,np.where(grid>=65,0,254)).astype('uint8')[::-1]
    with open(output/(name+'.pgm'),'wb') as file:
        file.write(f'P5\n{msg.info.width} {msg.info.height}\n255\n'.encode())
        file.write(pixels.tobytes())
    p=msg.info.origin.position
    (output/(name+'.yaml')).write_text(f'image: {name}.pgm\nmode: trinary\nresolution: {msg.info.resolution}\norigin: [{p.x}, {p.y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    saved.add(name)
for topic,name in [('/map','slam'),('/safe_map','safe_depth')]:
    node.create_subscription(OccupancyGrid,topic,lambda m,n=name:save(m,n),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+30
while len(saved)<2 and time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.2)
print('Saved maps',sorted(saved))
node.destroy_node()
rclpy.shutdown()
if len(saved)<2:raise RuntimeError('Both maps must be received')
