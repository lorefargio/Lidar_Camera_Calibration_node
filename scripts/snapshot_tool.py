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
        self.running = True  # Flag per gestire l'uscita
        
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('lidar_topic', '/lidar_points')
        
        self.img_sub = self.create_subscription(Image, self.get_parameter('image_topic').value, self.img_cb, 10)
        self.pc_sub = self.create_subscription(PointCloud2, self.get_parameter('lidar_topic').value, self.pc_cb, 10)
        
        self.last_img = None
        self.last_pc = None
        self.save_path = 'calibration_snapshots_' + time.strftime("%Y%m%d_%H%M%S")
        os.makedirs(self.save_path, exist_ok=True)
        
        self.count = 0
        self.window_name = "Calibration Capture"
        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL) # Crea la finestra esplicitamente

        print(f"\n[SNAPSHOT TOOL] Storage created: {self.save_path}")
        print(">> SPAZIO: Cattura snapshot")
        print(">> ESC: Esci in modo sicuro\n")

    def img_cb(self, msg):
        if not self.running:
            return

        self.last_img = msg
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Errore cv_bridge: {e}")
            return
        
        # Overlay UI
        display = cv_img.copy()
        cv2.putText(display, f"Captured: {self.count}", (30, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow(self.window_name, display)
        
        # Gestione tasti
        key = cv2.waitKey(1) & 0xFF
        if key == 32: # SPACE
            self.save_data()
        elif key == 27: # ESC
            self.shutdown_script()

        # Controllo se l'utente ha premuto la "X" della finestra
        if cv2.getWindowProperty(self.window_name, cv2.WND_PROP_VISIBLE) < 1:
            self.shutdown_script()

    def pc_cb(self, msg):
        if self.running:
            self.last_pc = msg

    def save_data(self):
        if self.last_img is None or self.last_pc is None:
            print("Avviso: Dati mancanti! Controlla i topic LiDAR e Camera.")
            return

        img_name = f"snapshot_{self.count:02d}.png"
        pcd_name = f"snapshot_{self.count:02d}.pcd"
        
        # Salva Immagine
        cv2.imwrite(os.path.join(self.save_path, img_name), self.bridge.imgmsg_to_cv2(self.last_img, "bgr8"))
        # Salva PCD
        self.write_pcd(os.path.join(self.save_path, pcd_name), self.last_pc)

        print(f"[*] Snapshot {self.count} salvato!")
        self.count += 1

    def write_pcd(self, path, msg):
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

    def shutdown_script(self):
        if self.running:
            print("\n[INFO] Chiusura in corso...")
            self.running = False
            cv2.destroyAllWindows()
            # Non chiamiamo rclpy.shutdown() qui per evitare conflitti con il loop principale

def main():
    rclpy.init()
    node = SnapshotTool()
    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print("\n[INFO] Interrotto da tastiera (Ctrl+C)")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()