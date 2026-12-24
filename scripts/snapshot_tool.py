#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
import message_filters
import cv2
from cv_bridge import CvBridge
import os
import time
import numpy as np
import sys

class SnapshotTool(Node):
    def __init__(self):
        super().__init__('snapshot_tool')
        self.bridge = CvBridge()
        self.running = True
        
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('lidar_topic', '/lidar_points')
        
        # Sincronizzazione Temporale
        self.img_sub = message_filters.Subscriber(self, Image, self.get_parameter('image_topic').value)
        self.pc_sub = message_filters.Subscriber(self, PointCloud2, self.get_parameter('lidar_topic').value)
        
        self.ts = message_filters.ApproximateTimeSynchronizer([self.img_sub, self.pc_sub], 10, 0.05)
        self.ts.registerCallback(self.sync_cb)
        
        self.last_img_msg = None
        self.last_pc_msg = None
        self.save_path = 'calibration_snapshots_' + time.strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.save_path, exist_ok=True)
        
        self.count = 0
        self.window_name = "Calibration Capture"
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)

        print(f"\n[SNAPSHOT TOOL] Storage created: {self.save_path}")
        print(">> SPAZIO: Cattura snapshot (Sincronizzati)")
        print(">> ESC o 'X': Esci in modo sicuro\n")

    def sync_cb(self, img_msg, pc_msg):
        if not self.running:
            return

        self.last_img_msg = img_msg
        self.last_pc_msg = pc_msg
        
        try:
            cv_img = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
            display = cv_img.copy()
            cv2.putText(display, f"SYNC READY - Captured: {self.count}", (30, 40), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            
            offset = self.offset_ms(img_msg, pc_msg)
            cv2.putText(display, f"Offset: {offset:.2f} ms", (30, 80), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            
            cv2.imshow(self.window_name, display)
        except Exception as e:
            self.get_logger().warn(f'Cannot show the image: {e}', throttle_duration_sec=2.0)

        # Gestione input tastiera all'interno del callback
        key = cv2.waitKey(1) & 0xFF
        if key == 32: # SPACE
            self.save_data()
        elif key == 27: # ESC
            self.shutdown_node()

        # Controllo chiusura finestra (X)
        if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
            self.shutdown_node()

    @staticmethod
    def offset_ms(a, b):
        sec = a.header.stamp.sec - b.header.stamp.sec
        return abs(sec * 1e3 + (a.header.stamp.nanosec - b.header.stamp.nanosec) * 1e-6)

    def save_data(self):
        if self.last_img_msg is None or self.last_pc_msg is None:
            print("Avviso: In attesa di dati sincronizzati...")
            return

        img_name = f"snapshot_{self.count:02d}.png"
        pcd_name = f"snapshot_{self.count:02d}.pcd"
        
        try:
            cv_img = self.bridge.imgmsg_to_cv2(self.last_img_msg, "bgr8")
            cv2.imwrite(os.path.join(self.save_path, img_name), cv_img)
            self.save_pcd_robust(os.path.join(self.save_path, pcd_name), self.last_pc_msg)

            offset_ms = self.offset_ms(self.last_img_msg, self.last_pc_msg)
            print(f"[*] Snapshot {self.count} salvato! (Offset: {offset_ms:.2f} ms)")
            self.count += 1
        except Exception as e:
            print(f"Errore durante il salvataggio: {e}")

    def save_pcd_robust(self, path, msg):
        ros_to_numpy = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}
        num_points = msg.width * msg.height
        extracted_fields = {}
        for field in msg.fields:
            if field.name in ['x', 'y', 'z', 'intensity']:
                dtype = ros_to_numpy.get(field.datatype, np.float32)
                extracted_fields[field.name] = np.ndarray(shape=(num_points,), dtype=dtype, buffer=msg.data, offset=field.offset, strides=(msg.point_step,)).astype(np.float32)

        points = np.zeros((num_points, 4), dtype=np.float32)
        points[:, 0] = extracted_fields.get('x', 0)
        points[:, 1] = extracted_fields.get('y', 0)
        points[:, 2] = extracted_fields.get('z', 0)
        points[:, 3] = extracted_fields.get('intensity', 0)
        mask = (points[:, 0] != 0) | (points[:, 1] != 0) | (points[:, 2] != 0)
        points = points[mask]

        header = f"# .PCD v0.7 - Point Cloud Data\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n"
        with open(path, 'wb') as f:
            f.write(header.encode('ascii'))
            f.write(points.tobytes())

    def shutdown_node(self):
        if self.running:
            print("\n[INFO] Chiusura in corso...")
            self.running = False
            cv2.destroyAllWindows()

def main():
    rclpy.init()
    node = SnapshotTool()
    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, SystemExit):
        print("\n[INFO] Interrotto dall'utente.")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
