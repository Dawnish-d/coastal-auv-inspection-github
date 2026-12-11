"""Conservative depth-slab projection of surveyed terrain and obstacles."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float64MultiArray
from .common import seabed, ROCKS, BOXES, MAP_SIZE, MAP_ORIGIN, RESOLUTION


class SafetyMap(Node):
    def __init__(self):
        super().__init__('depth_safety_map')
        self.depths = (4., 4.)
        self.pub = self.create_publisher(OccupancyGrid, '/safe_map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float64MultiArray, '/auv/depth_slab', self.slab, 10)
        self.grid = None
        self.create_timer(1., self.publish)

    def slab(self, msg):
        if len(msg.data) == 2 and tuple(msg.data) != self.depths:
            self.depths = tuple(msg.data)
            self.grid = None

    def publish(self):
        if self.grid is None:
            width, height = MAP_SIZE
            x = MAP_ORIGIN[0] + (np.arange(width) + .5) * RESOLUTION
            y = MAP_ORIGIN[1] + (np.arange(height) + .5) * RESOLUTION
            xx, yy = np.meshgrid(x, y)
            low, high = sorted(self.depths)
            # Half-metre vertical allowance covers tilted hull and clearance.
            blocked = seabed(xx, yy) > -high - .8
            blocked |= (xx < -12) | (xx > 19.5) | (np.abs(yy) > 13.5)
            for ox, oy, oz, radius in ROCKS:
                if -high - .6 <= oz + radius and -low + .6 >= oz - radius:
                    blocked |= (xx - ox)**2 + (yy - oy)**2 <= radius**2
            for ox, oy, oz, sx, sy, sz in BOXES:
                if -high - .6 <= oz + sz/2 and -low + .6 >= oz - sz/2:
                    blocked |= (np.abs(xx - ox) <= sx/2) & (np.abs(yy - oy) <= sy/2)
            # The photo target is a physical wall-like object.
            if low <= 5.3 and high >= 2.7:
                blocked |= (np.abs(xx - 13) < .2) & (np.abs(yy) < 1.2)
            self.grid = np.where(blocked, 100, 0).astype(np.int8).ravel().tolist()
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = RESOLUTION
        msg.info.width, msg.info.height = MAP_SIZE
        msg.info.origin.position.x, msg.info.origin.position.y = MAP_ORIGIN
        msg.info.origin.orientation.w = 1.
        msg.info.origin.position.z = -12.
        msg.data = self.grid
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = SafetyMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
