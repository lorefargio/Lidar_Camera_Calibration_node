# Professional Data Collection Guide (Formula Student)

For your setup (Hesai Pandar40P + ZED2i at 40-50cm height), follow this protocol to ensure sub-centimeter calibration accuracy.

## 1. Physical Setup
*   **Checkerboard:** Use a rigid board (not paper) to avoid warping.
*   **Ground Interference:** Because the sensors are low, the ground will be very close to the board. Use a board with a **white border** to help the LiDAR clustering algorithm distinguish the board from the asphalt.
*   **Lighting:** Avoid direct sunlight into the ZED2i lenses to prevent lens flare, which shifts the detected corner positions.

## 2. The "Coverage Matrix" Strategy
Do not just move the board randomly. You must satisfy the "Coverage Matrix" to solve for focal length and extrinsics accurately:

| Pose Type | Positions | Purpose |
| :--- | :--- | :--- |
| **Center Close** | 2m, centered | Sets the baseline translation. |
| **Four Corners** | 3m, Top-L, Top-R, Bot-L, Bot-R | Fixes the Intrinsic Distortion and FOV limits. |
| **Tilted Poses** | 4m, tilt ±30° (Pitch & Yaw) | Essential for solving the Rotation Matrix ($R$). |
| **Far Range** | 6m - 8m, centered | Ensures accuracy at racing speeds/distances. |

## 3. The "Static 3-Second Rule"
LiDAR and Camera data are often not perfectly hardware-synced. 
1.  Move the board to a position.
2.  **Hold it perfectly still for 3 seconds.**
3.  This ensures that the "latest" LiDAR frame and "latest" Camera frame represent the exact same physical state.

## 4. Ground-Level Specific Advice
Since your objects (cones) are on the ground:
*   Ensure at least 5 of your calibration poses have the board **touching the ground**. 
*   This helps calibrate the "Pitch" angle ($X$-axis rotation), which is the most critical angle for projecting 3D points onto the ground plane in your fusion pipeline.
