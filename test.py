import math, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

def yaw(q): return 2.0 * math.atan2(q.z, q.w)

class Cal(Node):
    def __init__(self):
        super().__init__('yaw_cal')
        self.gyro = 0.0; self.t = None
        self.ctrl = self.filt = None
        self.create_subscription(Imu, '/imu/data', self.imu, 50)
        self.create_subscription(Odometry, '/diffbot_base_controller/odom', lambda m: self.upd('ctrl', m), 20)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: self.upd('filt', m), 20)
        self.create_timer(1.0, self.show)
    def imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t is not None: self.gyro += m.angular_velocity.z * (t - self.t)
        self.t = t
    def upd(self, name, m):
        y = yaw(m.pose.pose.orientation)
        s = getattr(self, name + '_s', None)
        if s is None: setattr(self, name + '_s', y); setattr(self, name + '_u', 0.0); setattr(self, name + '_p', y); return
        d = math.atan2(math.sin(y - getattr(self, name + '_p')), math.cos(y - getattr(self, name + '_p')))
        setattr(self, name + '_u', getattr(self, name + '_u') + d); setattr(self, name + '_p', y)
    def show(self):
        deg = lambda v: round(math.degrees(v or 0.0), 1)
        self.get_logger().info(f"gyro {deg(self.gyro)}  wheel-odom {deg(getattr(self,'ctrl_u',0))}  filtered {deg(getattr(self,'filt_u',0))}")

rclpy.init(); rclpy.spin(Cal())
