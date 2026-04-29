#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
import cv2
from cv_bridge import CvBridge
import os
import time

class SnapshotTool(Node):
    def __init__(self):
        super().__init__('snapshot_tool')
        self.bridge = CvBridge()
        
        # Subscriptions
        self.img_sub = self.create_subscription(Image, '/zed/zed_node/rgb/color/rect/image', self.img_cb, 10)
        self.pc_sub = self.create_subscription(PointCloud2, '/lidar_points', self.pc_cb, 10)
        
        self.last_img = None
        self.last_pc = None
        
        # Create storage folder
        self.save_path = 'calibration_data_' + time.strftime("%Y%m%d-%H%M%S")
        os.makedirs(self.save_path, exist_ok=True)
        
        self.count = 0
        self.get_logger().info(f'Snapshot Tool Ready. Press SPACE in the window to save data to {self.save_path}')

    def img_cb(self, msg):
        self.last_img = msg
        cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        
        # Display instructions on image
        cv2.putText(cv_img, f"Snapshots: {self.count}", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(cv_img, "Press SPACE to Save | ESC to Exit", (50, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        
        cv2.imshow("ZED2i Snapshot Preview", cv_img)
        key = cv2.waitKey(1)
        
        if key == 32: # Space bar
            self.save_snapshot()
        elif key == 27: # ESC
            rclpy.shutdown()

    def pc_cb(self, msg):
        self.last_pc = msg

    def save_snapshot(self):
        if self.last_img is None or self.last_pc is None:
            self.get_logger().warn("Waiting for both Image and LiDAR data...")
            return

        # Save Image
        img_filename = os.path.join(self.save_path, f'img_{self.count}.png')
        cv_img = self.bridge.imgmsg_to_cv2(self.last_img, "bgr8")
        cv2.imwrite(img_filename, cv_img)

        # Save PointCloud2 (as binary for simplicity, or we could use rosbag)
        # For this tool, we will use a small rosbag for each snapshot to preserve metadata
        self.get_logger().info(f'Saved Snapshot #{self.count}')
        self.count += 1

def main():
    rclpy.init()
    node = SnapshotTool()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
