import time
import numpy as np

import ros2_node
from abb_control.arm_control_client import ArmControlClient


def main():
    ros2_node.init("debug_camera_pose")
    arm = ArmControlClient()
    time.sleep(2.0)

    for i in range(5):
        pose = arm.get_camera_pose()
        if pose is None:
            print(f"[{i}] get_camera_pose() -> None (not available yet)")
        else:
            x, y, z, w, qx, qy, qz = pose
            print(f"[{i}] world<-camera_color_frame: "
                  f"pos=({x:.4f}, {y:.4f}, {z:.4f})  quat(wxyz)=({w:.4f}, {qx:.4f}, {qy:.4f}, {qz:.4f})")
        time.sleep(1.0)

    ros2_node.shutdown()


if __name__ == "__main__":
    main()
