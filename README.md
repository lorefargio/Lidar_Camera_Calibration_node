# LiDAR-Camera Calibration Node (Formula Student)

This package provides a high-precision calibration tool for the **Hesai Pandar40P** LiDAR and **ZED2i** Stereo Camera. It is optimized for **ROS2 Humble** and designed for the rigorous standards of autonomous racing.

## 1. Project Documentation
For a deep dive into the methodology and theory, please refer to the documentation in the `/docs` folder:
*   [**Calibration Theory**](docs/calibration_theory.md): Detailed explanation of Intrinsic ($K$) and Extrinsic ($R, t$) parameters.
*   [**Intrinsic Calibration Guide**](docs/intrinsic_calibration.md): Step-by-step instructions for calibrating the ZED2i using Zhang's Method.

---

## 2. Data Collection (Snapshot Method - Recommended)

Instead of recording a long rosbag, use the **Snapshot Tool** to capture perfectly synchronized pairs of data only when the board is static.

### Running the Tool
1.  Launch your LiDAR and ZED2i nodes.
2.  Run the tool:
    ```bash
    python3 src/Lidar_Camera_Calibration_node/scripts/snapshot_tool.py
    ```
3.  **To Save:** Press `SPACE` in the image window.
4.  **Result:** Images and PointClouds will be saved in a timestamped folder (e.g., `calibration_data_20260429/`).

## 3. Data Collection (Rosbag Method)
...

## 3. Calibration Procedure

### Step 1: Intrinsic Calibration (Camera)
Ensure your ZED2i is calibrated. If not, follow the guide in `docs/intrinsic_calibration.md` or run:
```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.05 --ros-args -r image:=/zed/zed_node/rgb/color/rect/image
```

### Step 2: Running the Extrinsic Calibration
1.  Play the recorded bag:
    ```bash
    ros2 bag play your_data.mcap
    ```
2.  Launch the calibration node:
    ```bash
    ros2 run lidar_camera_calibration_node calibration_node --ros-args -p board_width:=9 -p board_height:=6
    ```

---

## 4. Visualization & Validation

### Method A: OpenCV Window (Default)
The node automatically opens a window named **"Calibration Projection"**. 
*   It overlays the `/lidar_points` onto the `/zed/.../image` in real-time.
*   **Color-coding:** Points are colored by depth (Red = Close, Blue = Far) to verify alignment with physical objects.

### Method B: RViz2 (Recommended)
You can launch RViz2 with the pre-configured settings for this project:
```bash
rviz2 -d src/Lidar_Camera_Calibration_node/rviz/calibration.rviz
```
*   **Fixed Frame:** Set to `hesai_lidar`.
*   **Point Cloud:** Displays `/lidar_points` with axis-based coloring.
*   **Camera Image:** Displays `/zed/zed_node/rgb/color/rect/image` in a dedicated panel.

---

## 5. Technical Implementation Details
*   **Topic Mapping:** Defaulted to `/lidar_points` and `/zed/zed_node/rgb/color/rect/image`.
*   **LiDAR Processing:** Uses PCL RANSAC for robust checkerboard plane estimation.
*   **Optimization:** Employs **Ceres Solver** for non-linear minimization of reprojection errors.
*   **Compute:** Optimized for **NVIDIA T1000** architecture.

