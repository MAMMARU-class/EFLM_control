import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy

qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)


def next_phase(phase, contact):
    if contact.any():
        phase = 'LEFT_STANCE' if contact[0] else 'RIGHT_STANCE'
    elif phase.endswith('STANCE'):
        phase = 'FLIGHT_TO_RIGHT' if phase=='LEFT_STANCE' else 'FLIGHT_TO_LEFT'
    elif not phase:
        phase = 'FLIGHT_TO_LEFT'
    return phase


def run(name, factory):
    rclpy.init(args=[])
    node = rclpy.create_node(name)
    try:
        factory(node)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
