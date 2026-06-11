# Calibration Theory: Intrinsic and Extrinsic Parameters

In the context of LiDAR-Camera fusion, calibration is the process of defining the mathematical relationship between the 3D world, the LiDAR sensor, and the Camera sensor.

## 1. Intrinsic Parameters (Camera)

Intrinsic parameters are internal to the camera and define how 3D points in the **camera coordinate frame** are projected onto the **2D image plane**.

The intrinsic matrix $`K`$ is a $`3 \times 3`$ matrix:
$$
K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}
$$

*   **$`f_x, f_y`$ (Focal Length):** The distance between the lens and the image sensor, expressed in pixels.
*   **$`c_x, c_y`$ (Principal Point):** The pixel coordinates of the optical center (usually near the center of the image).
*   **Distortion Coefficients ($`k_1, k_2, p_1, p_2, k_3`$):** Mathematically correct for lens imperfections (radial and tangential distortion).

**Why are they important?** Without accurate intrinsics, straight lines in the real world will appear curved in the image, and the mapping from 3D to 2D will be geometrically incorrect.

---

## 2. Extrinsic Parameters (LiDAR-Camera)

Extrinsic parameters define the **spatial relationship** (Position and Orientation) between the LiDAR and the Camera. This is represented by a Rigid Body Transformation in 3D space.

The transformation consists of:
*   **Rotation ($`R`$):** A $`3 \times 3`$ matrix (or a quaternion/Euler angles) representing the orientation of the LiDAR relative to the Camera.
*   **Translation ($`t`$):** A $`3 \times 1`$ vector representing the $`(x, y, z)`$ offset between the two sensors.

Together, they form a $`4 \times 4`$ homogeneous transformation matrix $`T`$:
$$
T = \begin{bmatrix} R & t \\ 0 & 1 \end{bmatrix}
$$

**Why are they important?** Extrinsics allow us to project a point $`P_L`$ from the LiDAR frame into the Camera frame $`P_C`$:
$$
P_C = R \cdot P_L + t
$$

Once in the camera frame, we use the **Intrinsic Matrix $`K`$** to find the pixel $`(u, v)`$ where that LiDAR point should appear.

---

## 3. The Combined Projection Equation

The final goal of our calibration node is to solve this equation for every point in your Pandar40P point cloud:

$$
s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = K \cdot [R | t] \cdot \begin{bmatrix} X \\ Y \\ Z \\ 1 \end{bmatrix}
$$

Where:
*   $`(X, Y, Z)`$ are the LiDAR coordinates.
*   $`(u, v)`$ are the resulting pixel coordinates.
*   $`s`$ is an arbitrary scale factor.
