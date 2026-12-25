# Professional Data Collection Guide (Formula Student)

For your setup (Hesai Pandar40P + ZED2i at 40-50cm height), follow this protocol.

## 1. Physical Setup
*   **Checkerboard:** Use a rigid board (not paper) to avoid warping.
*   **Ground Interference:** Because the sensors are low, the ground will be very close to the board. Use a board with a **white border** to help the LiDAR clustering algorithm distinguish the board from the asphalt.
*   **Lighting:** Avoid direct sunlight into the ZED2i lenses to prevent lens flare, which shifts the detected corner positions.

## 2. The "Coverage Matrix" Strategy
Do not just move the board randomly. Pitch and vertical translation have the same effect on boards at one distance: only
**different distances** separate them. The snapshots of May 2026 were all between 2.2 and 3.1 m, and left the pitch
uncertain by 1.3 degrees (22 px).

| Distance | Poses | Positions |
| :--- | :--- | :--- |
| **2 m** | 4-5 | left, centre, right; one near the ground, one raised to about 1 m |
| **4 m** | 4-5 | left, centre, right; one near the ground, one raised to about 1.5 m |
| **6 m** | 4-5 | left, centre, right; one near the ground, one as high as possible |
| **8 m** | 3-4 | only if the board is still detected |

*   In half of the poses tilt the board by 20-30 degrees, in different directions.
*   The current board (0.386 x 0.274 m) is hit by few rings beyond 4 m. For 6-8 m use a larger one, such as A1 or A0,
    and update `board_*` and `square_size` in `config/params.yaml`.
*   Set `roi_y_max` (5 m by default) beyond the farthest board and `roi_z_max` above the highest one.
*   Mount the sensors as they are when driving and do not touch them until the end of the test day.

## 3. The "Static 3-Second Rule"
LiDAR and Camera data are often not perfectly hardware-synced. 
1.  Move the board to a position.
2.  **Hold it perfectly still for 3 seconds.**
3.  This ensures that the "latest" LiDAR frame and "latest" Camera frame represent the exact same physical state.

## 4. Ground-Level Specific Advice
Since your objects (cones) are on the ground:
*   In the poses "near the ground" of the table, one for each distance up to 6 m, the board must **touch the ground**.
*   Together with the raised ones, they determine the "Pitch" angle ($X$-axis rotation).
