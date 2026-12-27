"""Run with an isolated ROS_DOMAIN_ID and a running simulation."""
import math
import time
import rclpy
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('eflm_test')
buf = Buffer()
listener = TransformListener(buf, node)
samples = {}
for topic, cls in [('motor_states', JointState), ('imu/data', Imu),
                   ('joint_states', JointState), ('ground_truth/odom', Odometry)]:
    samples[topic] = []
    node.create_subscription(cls, topic, samples[topic].append, 100)
pub = node.create_publisher(Float64MultiArray, 'motor_commands', 1)
cmd = Float64MultiArray(data=[0.5, -0.2, 0.3, -0.1])
timer = node.create_timer(.002, lambda: pub.publish(cmd))


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)


spin(3)
timer.cancel()
spin(.4)
for topic, data in samples.items():
    assert data, topic
    stamps = [x.header.stamp.sec+x.header.stamp.nanosec*1e-9 for x in data]
    print(topic, len(data), round((len(data)-1)/(stamps[-1]-stamps[0]), 2))
motors = samples['motor_states']
assert any(list(x.effort) == list(cmd.data) for x in motors)
assert not any(motors[-1].effort)
assert any(abs(x.velocity[0]) > .001 for x in motors)
for x in samples['joint_states']:
    assert len(x.name) == 10 and all(map(math.isfinite, x.position+x.velocity+x.effort))
for side in ['left', 'right']:
    for link in ['toe', 'spring_lower']:
        buf.lookup_transform('world', side+'_'+link, rclpy.time.Time())
    # The spring endpoint D lies 30 mm behind the toe link origin.
    delta = buf.lookup_transform(side+'_toe', side+'_spring_lower',
                                 rclpy.time.Time()).transform.translation
    residual = math.dist([delta.x, delta.y, delta.z], [-.03, 0, 0])
    print(side, 'closure (m)', residual)
    assert residual < .001
print('PASS')
