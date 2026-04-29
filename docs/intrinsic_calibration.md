# Intrinsic Camera Calibration: Methodology

For a high-performance project like Formula Student, relying solely on the ZED2i factory calibration is often insufficient due to potential changes caused by mounting stress or vibrations. We propose a manual intrinsic calibration using the **ROS2 Camera Calibrator**.

## 1. The Method: Zhang's Algorithm
The standard approach for intrinsic calibration is **Zhang's Method**, which uses multiple views of a planar checkerboard.

### Why this method?
*   **Robustness:** It provides a statistically sound estimation of the focal length and principal point by solving a series of homographies.
*   **Distortion Mapping:** It accurately models the "Fish-eye" or "Brown-Conrady" distortion typical of wide-angle lenses like the ZED2i.

## 2. Practical Execution in ROS2 Humble

The `camera_calibration` package is the standard tool for this task.

### Step 1: Install the Tool
```bash
sudo apt update
sudo apt install ros-humble-camera-calibration
```

### Step 2: Run the Calibrator
With your ZED2i node running and publishing to `/zed/zed_node/rgb/color/rect/image`, run:
```bash
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.05 --ros-args -r image:=/zed/zed_node/rgb/color/rect/image
```
*   `--size`: Number of internal corners (width x height).
*   `--square`: Size of one square in meters (e.g., 0.05 for 5cm).

### Step 3: Capture Poses
Move the checkerboard in the camera's FOV until the bars (X, Y, Size, Skew) in the UI turn green.
*   **X/Y:** Move board to left/right and top/bottom edges.
*   **Size:** Move board closer and further away.
*   **Skew:** Tilt the board at different angles.

## 3. Output and Validation
Once the "CALIBRATE" button becomes active:
1.  Click **CALIBRATE**. The tool will calculate the $K$ matrix and $D$ coefficients.
2.  Click **SAVE**. The results will be stored in `/tmp/calibrationdata.tar.gz`.
3.  Click **COMMIT**. This will send the new calibration to the ZED2i node, which will then publish it on the `/zed/zed_node/rgb/color/rect/camera_info` topic.

## 4. Why this is critical for Fusion
The LiDAR projection is extremely sensitive to the Principal Point ($c_x, c_y$). An error of just 5 pixels in the intrinsics can lead to a 10-15cm misalignment of the LiDAR points at a distance of 10 meters, making the fusion useless for autonomous racing.
