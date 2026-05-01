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

class SnapshotTool(Node):
    def __init__(self):
        super().__init__('snapshot_tool')
        self.bridge = CvBridge()
        
        self.declare_parameter('image_topic', '/zed/zed_node/rgb/color/rect/image')
        self.declare_parameter('lidar_topic', '/lidar_points')
        
        # Sincronizzazione Temporale
        self.img_sub = message_filters.Subscriber(self, Image, self.get_parameter('image_topic').value)
        self.pc_sub = message_filters.Subscriber(self, PointCloud2, self.get_parameter('lidar_topic').value)
        
        # Usiamo ApproximateTimeSynchronizer per accoppiare i frame più vicini temporalmente
        # Slop di 0.05s (50ms) è ragionevole per LIDAR a 10Hz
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
        print(">> ESC: Esci\n")

    def sync_cb(self, img_msg, pc_msg):
        self.last_img_msg = img_msg
        self.last_pc_msg = pc_msg
        
        try:
            cv_img = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
            display = cv_img.copy()
            cv2.putText(display, f"SYNC READY - Captured: {self.count}", (30, 40), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            
            # Mostra offset temporale in ms
            t_img = img_msg.header.stamp.sec + img_msg.header.stamp.nanosec * 1e-9
            t_pc = pc_msg.header.stamp.sec + pc_msg.header.stamp.nanosec * 1e-9
            offset = abs(t_img - t_pc) * 1000
            cv2.putText(display, f"Offset: {offset:.2f} ms", (30, 80), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            
            cv2.imshow(self.window_name, display)
        except Exception as e:
            # Silenzioso per non intasare il log, ma utile per debug
            pass

        key = cv2.waitKey(1) & 0xFF
        if key == 32: # SPACE
            self.save_data()
        elif key == 27: # ESC
            cv2.destroyAllWindows()
            # Non facciamo rclpy.shutdown qui per permettere una chiusura pulita dal main

    def save_data(self):
        if self.last_img_msg is None or self.last_pc_msg is None:
            print("Avviso: In attesa di dati sincronizzati...")
            return

        img_name = f"snapshot_{self.count:02d}.png"
        pcd_name = f"snapshot_{self.count:02d}.pcd"
        
        # Salva Immagine
        cv_img = self.bridge.imgmsg_to_cv2(self.last_img_msg, "bgr8")
        cv2.imwrite(os.path.join(self.save_path, img_name), cv_img)
        
        # Salva PCD in modo robusto
        self.save_pcd_robust(os.path.join(self.save_path, pcd_name), self.last_pc_msg)

        offset_ms = abs(self.last_img_msg.header.stamp.nanosec - self.last_pc_msg.header.stamp.nanosec) * 1e-6
        print(f"[*] Snapshot {self.count} salvato! (Offset: {offset_ms:.2f} ms)")
        self.count += 1

    def save_pcd_robust(self, path, msg):
        # Mappa dei tipi ROS a tipi Numpy
        ros_to_numpy = {
            1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
            5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64
        }

        num_points = msg.width * msg.height
        
        # Estraiamo i campi x, y, z, intensity usando gli stride (point_step)
        # Questo evita qualsiasi errore di allineamento
        extracted_fields = {}
        for field in msg.fields:
            if field.name in ['x', 'y', 'z', 'intensity']:
                dtype = ros_to_numpy.get(field.datatype, np.float32)
                # Creiamo una vista del buffer usando lo stride di 26 byte (point_step)
                extracted_fields[field.name] = np.ndarray(
                    shape=(num_points,),
                    dtype=dtype,
                    buffer=msg.data,
                    offset=field.offset,
                    strides=(msg.point_step,)
                ).astype(np.float32)

        # Creiamo l'array finale (N, 4)
        points = np.zeros((num_points, 4), dtype=np.float32)
        points[:, 0] = extracted_fields.get('x', 0)
        points[:, 1] = extracted_fields.get('y', 0)
        points[:, 2] = extracted_fields.get('z', 0)
        points[:, 3] = extracted_fields.get('intensity', 0)

        # Filtro: Rimuoviamo i punti (0,0,0) che sono tipicamente "no-return" o errori
        mask = (points[:, 0] != 0) | (points[:, 1] != 0) | (points[:, 2] != 0)
        points = points[mask]

        header = f"""# .PCD v0.7 - Point Cloud Data
VERSION 0.7
FIELDS x y z intensity
SIZE 4 4 4 4
TYPE F F F F
COUNT 1 1 1 1
WIDTH {len(points)}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {len(points)}
DATA binary
"""
        with open(path, 'wb') as f:
            f.write(header.encode('ascii'))
            f.write(points.tobytes())

def main():
    rclpy.init()
    node = SnapshotTool()
    try:
        # Usiamo uno spin semplice, la gestione tasti è nel callback grazie a cv2.waitKey
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        print("\n[INFO] Chiusura in corso...")
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
