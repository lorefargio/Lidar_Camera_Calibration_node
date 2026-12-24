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
The ZED driver already applies its factory calibration to the `rect` image, so use the **raw** one. Check its name with `ros2 topic list`: it changes with the version of `zed_wrapper`.
```bash
ros2 run camera_calibration cameracalibrator --size 10x7 --square 0.025 --no-service-check --ros-args -r image:=<raw image topic>
```
*   `--size`: Number of internal corners (width x height).
*   `--square`: Size of one square in meters (0.025 for the board in `config/params.yaml`).

### Step 3: Capture Poses
Move the checkerboard in the camera's FOV until the bars (X, Y, Size, Skew) in the UI turn green.
*   **X/Y:** Move board to left/right and top/bottom edges.
*   **Size:** Move board closer and further away.
*   **Skew:** Tilt the board at different angles.

## 3. Output and Validation
Once the "CALIBRATE" button becomes active:
1.  Click **CALIBRATE**. The tool will calculate the $K$ matrix and $D$ coefficients.
2.  Click **SAVE**. The results will be stored in `/tmp/calibrationdata.tar.gz`.
3.  Compare the result with the raw `CameraInfo`: if they agree, keep the factory calibration.

`COMMIT` does not work: the ZED driver has no service to receive a calibration. The matrix in `config/params.yaml` must be the one of the image the snapshots contain, that is the `CameraInfo` of the `rect` image.

## 4. Why this is critical for Fusion
The LiDAR projection is extremely sensitive to the Principal Point ($c_x, c_y$). With $f \approx 1000$ px, an error of 5 pixels is a 5 cm misalignment at 10 meters.
