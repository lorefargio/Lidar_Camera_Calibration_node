# Calibration Metrics & Validation Guide

To prove that your LiDAR-Camera fusion is scientifically sound for Formula Student, you must evaluate the **Reprojection Error**.

## 1. Primary Metric: RMSE (Pixels)
The Root Mean Square Error (RMSE) represents the average distance between a projected LiDAR corner and its corresponding detected pixel in the ZED2i image.

| RMSE Value | Grade | Meaning for Racing |
| :--- | :--- | :--- |
| **< 1.5 px** | **Platinum** | Perfect. Cones at 20m will be localized within 2-3cm. |
| **1.5 - 3.0 px** | **Competition Ready** | Standard for FS Driverless. Reliable for SLAM/Perception. |
| **3.0 - 5.0 px** | **Borderline** | Visible misalignment. May cause "ghosting" in fusion. |
| **> 5.0 px** | **FAIL** | Recalibrate. Check if sensors moved during recording. |

## 2. Spatial Consistency
A good calibration should be consistent across the entire Field of View (FOV).
*   **Check:** Does the RMSE increase significantly in the corners of the image? If yes, your **Intrinsic Distortion Coefficients ($D$)** are likely incorrect.
*   **Check:** Is the error high only at far distances? If yes, your **Pitch/Yaw rotation** is likely off by 0.1 - 0.5 degrees.

## 3. The "Visual Ground Truth" Test
Before deploying to the car:
1.  Place a standard FS cone at 5 meters.
2.  Run the calibration node with the projection window.
3.  The LiDAR points must follow the **contour** of the cone. If the "point cloud cone" is shifted left/right of the "visual cone," your translation vector ($t$) needs adjustment.
