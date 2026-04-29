#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
import cv2
from cv_bridge import CvBridge
import os
import time
import struct

class SnapshotTool(Node):
    def __init__(self):
        super().__init__('snapshot_tool')
        self.bridge = CvBridge()
        
        # Topic names (aligned with ZED2i and Hesai setup)
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('lidar_topic', '/lidar_points')
        
        self.img_sub = self.create_subscription(Image, self.get_parameter('image_topic').value, self.img_cb, 10)
        self.pc_sub = self.create_subscription(PointCloud2, self.get_parameter('lidar_topic').value, self.pc_cb, 10)
        
        self.last_img = None
        self.last_pc = None
        self.save_path = 'calibration_snapshots_' + time.strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.save_path, exist_ok=True)
        
        self.count = 0
        print(f"\n[SNAPSHOT TOOL] Storage created: {self.save_path}")
        print(">> Press SPACE in the window to capture a sensor pair.")
        print(">> Press ESC to finish.\n")

    def img_cb(self, msg):
        self.last_img = msg
        cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        
        # User Interface Overlay
        display = cv_img.copy()
        cv2.putText(display, f"Captured: {self.count}", (30, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(display, "SPACE: Capture Snapshot", (30, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.imshow("Calibration Capture", display)
        
        key = cv2.waitKey(1)
        if key == 32: self.save_data()
        elif key == 27: rclpy.shutdown()

    def pc_cb(self, msg):
        self.last_pc = msg

    def save_data(self):
        if self.last_img is None or self.last_pc is None:
            print("Warning: Missing sensor data (check if topics are publishing)")
            return

        # 1. Save Image
        img_name = f"snapshot_{self.count:02d}.png"
        cv2.imwrite(os.path.join(self.save_path, img_name), self.bridge.imgmsg_to_cv2(self.last_img, "bgr8"))

        # 2. Save PointCloud as simple PCD (Binary format for speed)
        pcd_name = f"snapshot_{self.count:02d}.pcd"
        self.write_pcd(os.path.join(self.save_path, pcd_name), self.last_pc)

        print(f"[*] Snapshot {self.count} saved: {img_name} & {pcd_name}")
        self.count += 1

    def write_pcd(self, path, msg):
        """Minimal PCD writer for PointXYZI"""
        header = f"""# .PCD v0.7 - Point Cloud Data
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {msg.width}
HEIGHT {msg.height}
VIEWPOINT 0 0 0 1 0 0 0
POINTS {msg.width * msg.height}
DATA binary
"""
        with open(path, 'wb') as f:
            f.write(header.encode('ascii'))
            f.write(msg.data)

def main():
    rclpy.init()
    node = SnapshotTool()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
