# LiDAR-Camera Calibration Node (Formula Student)

This package provides a professional-grade calibration tool for the **Hesai Pandar40P** LiDAR and **ZED2i** Stereo Camera. Optimized for **ROS2 Humble**, it utilizes non-linear optimization (Ceres Solver) and intensity-based filtering to achieve the sub-centimeter accuracy required for autonomous racing.

---

## Project Documentation
This README serves as a quick-start hub. For deep dives into specific topics, refer to our comprehensive documentation:
*   [**Calibration Theory**](docs/calibration_theory.md): Understand the mathematical foundations of Intrinsics ($K$) and Extrinsics ($R, t$).
*   [**Recording Protocol**](docs/recording_guide.md): Critical physical setup and the "Coverage Matrix" strategy for optimal data.
*   [**Intrinsic Calibration**](docs/intrinsic_calibration.md): Step-by-step guide for calibrating the ZED2i before fusion.
*   [**Metrics & Grading**](docs/metrics_guide.md): How to interpret RMSE and validate your results scientifically.
*   [**Research Methodology**](docs/research_paper_plan.md): Detailed algorithm breakdown (Intensity Filtering, PCA, Ceres) for thesis/paper writing.

---

## Step-by-Step Calibration Workflow

### Phase 1: Preparation & Setup
1.  **Intrinsic Calibration:** Ensure your ZED2i is calibrated. If not, follow the [Intrinsic Guide](docs/intrinsic_calibration.md).
2.  **Physical Arrangement:** Mount the checkerboard rigidly. If mounting sensors low (40-50cm), ensure the board has a white border to help separate it from the ground. Review the [Recording Protocol](docs/recording_guide.md).

### Phase 2: Data Collection (The Snapshot Tool)
Instead of recording high-volume rosbags, use our interactive tool to capture perfectly synchronized sensor pairs only when the board is static.

1.  **Launch Sensors:** Ensure your LiDAR (`/lidar_points`) and Camera (`/zed/...`) nodes are active.
2.  **Run Tool:**
    ```bash
    python3 src/Lidar_Camera_Calibration_node/scripts/snapshot_tool.py
    ```
3.  **Capture Strategy:** 
    *   Follow the **"3-Second Rule"**: Hold the board still for 3 seconds before capturing to ensure sensor synchronization.
    *   Satisfy the **"Coverage Matrix"**: Capture 15-20 poses covering center-close, all four corners of the image, and various tilts.
4.  **Output:** Snapshots are saved in `calibration_snapshots_YYYYMMDD_HHMMSS/`.

### Phase 3: Batch Calibration (Offline Mode)
Run the calibration node on your captured snapshots. This mode allows for repeatable, stable optimization.

1.  **Execute Calibration:**
    ```bash
    ros2 run lidar_camera_calibration_node calibration_node --ros-args -p snapshot_dir:=path/to/your/snapshots/
    ```
2.  **Processing:** The node uses **Intensity-Based Filtering** to isolate the board from asphalt noise and **Ceres Solver** for global non-linear refinement.
3.  **Result:** A `calibration_results.yaml` file is generated with your final transformation matrices.

### Phase 4: Validation & Performance Grading
1.  **Check RMSE:** The terminal will display the Root Mean Square Error. Refer to the [Metrics Guide](docs/metrics_guide.md) for grading:
    *   **< 1.5 px:** Platinum (Excellent)
    *   **1.5 - 3.0 px:** Competition Ready
    *   **> 5.0 px:** Recalibrate Required
2.  **Visual Proof:** Verify the alignment in RViz2 using our pre-configured layout:
    ```bash
    rviz2 -d src/Lidar_Camera_Calibration_node/rviz/calibration.rviz
    ```

---

## Installation & Prerequisites
*   **OS:** Ubuntu 22.04 with ROS2 Humble.
*   **Libraries:** OpenCV, PCL (standard), and Ceres Solver.
    ```bash
    sudo apt install libceres-dev
    ```
> **Note:** During build, you may see PCL warnings regarding `pcap` or `png` features. These can be ignored as they do not affect the calibration logic.
*   **Build:**
    ```bash
    colcon build --packages-select lidar_camera_calibration_node
    ```
