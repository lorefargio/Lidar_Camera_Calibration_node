# LiDAR-Camera Calibration Node (Formula Student)

This package provides a high-precision calibration tool for the **Hesai Pandar40P** LiDAR and **ZED2i** Stereo Camera. It uses a checkerboard-based method with a coarse-to-fine optimization pipeline.

## 1. Data Collection (Rosbag Recording)

To achieve high-quality calibration, the recording process must be precise.

### Prerequisites
*   A large checkerboard (min 10x7 squares, known square size).
*   Sensors must be rigidly mounted on the vehicle.
*   Good lighting conditions.

### Recording Procedure
1.  **Stationary Setup:** Keep the car completely stationary on a flat surface.
2.  **Board Movement:** Move the checkerboard to at least **15 different positions**.
    *   Include various distances (2m, 4m, 6m).
    *   Include various angles (tilted left, right, up, down).
    *   Ensure the board covers different parts of the image (center, corners).
3.  **Static Poses:** Hold the board still for 2-3 seconds at each position to allow for sharp data capture.

### Recording Command
```bash
ros2 bag record /hesai/pandar /zed/zed_node/left/image_rect_color /zed/zed_node/left/camera_info /tf /tf_static
```

## 2. Calibration Procedure

### Step 1: Intrinsic Calibration (Camera)
Ensure your ZED2i is calibrated. If not, use the `camera_calibration` tool:
```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.05 image:=/zed/zed_node/left/image_rect_color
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

## 3. Visualization

The node provides two ways to visualize the fusion quality:

### Method A: OpenCV Window (Default)
A window named "Calibration Projection" will open automatically, showing the LiDAR points projected onto the camera image. Points are colorized by distance:
*   **Red/Yellow:** Close range.
*   **Blue/Purple:** Far range.

### Method B: RViz2
If you prefer RViz, you can add a `PointCloud2` display and change its "Style" to `Points`. Set the "Fixed Frame" to `zed2i_left_optical_frame`.

## 4. Implementation Details

*   **LiDAR Corner Detection:** Uses PCL's RANSAC to detect the checkerboard plane, followed by a bounding-box analysis to find corner points.
*   **Optimization:** Employs **Ceres Solver** to minimize the reprojection error across all captured poses.
*   **Hardware:** Optimized for NVIDIA T1000 using OpenCV's parallel processing.

## 5. Paper Reference
When citing this work for your Formula Student paper, please refer to the "Intensity-Enhanced Hybrid Calibration" methodology implemented in this repository.
