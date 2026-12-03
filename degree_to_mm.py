import math
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionFK
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState

POSES = {
    "init":          [-60, -65, -100, 170, -60, 0],
    "approach_wave": [-93, -65, -107, 267, -90, 90],
    "wave_left":     [-93, -65, -107, 267, -120, 90],
    "wave_right":    [-93, -65, -107, 267, -45, 90],
}
JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
]

def quat_to_rpy_deg(x, y, z, w):
    tx, ty, tz, tw = -y, x, w, -z
    sinr = 2.0 * (tw * tx + ty * tz)
    cosr = 1.0 - 2.0 * (tx * tx + ty * ty)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (tw * ty - tz * tx)))
    pitch = math.asin(sinp)
    siny = 2.0 * (tw * tz + tx * ty)
    cosy = 1.0 - 2.0 * (ty * ty + tz * tz)
    yaw = math.atan2(siny, cosy)
    return [round(math.degrees(a), 2) for a in (roll, pitch, yaw)]

rclpy.init()
node = Node("fk_helper")
cli = node.create_client(GetPositionFK, "/compute_fk")
cli.wait_for_service()

for name, degs in POSES.items():
    req = GetPositionFK.Request()
    req.header.frame_id = "base_link"
    req.fk_link_names = ["tool0"]
    rs = RobotState()
    rs.joint_state = JointState(name=JOINTS, position=[math.radians(d) for d in degs])
    req.robot_state = rs
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut)
    p = fut.result().pose_stamped[0].pose
    xyz_table = [round(-p.position.x * 1000, 1), round(-p.position.y * 1000, 1), round(p.position.z * 1000, 1)]
    rpy_table = quat_to_rpy_deg(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    print(f"  - name: {name}")
    print(f"    target_xyz: {xyz_table}")
    print(f"    target_rpy: {rpy_table}")
    print(f"    seed_from_joint_states: false")
    print(f"    seed_joints: {degs}")
    print(f"    duration: 2.0")
    print(f"    sleep_after: 0.5\n")

node.destroy_node()
rclpy.shutdown()