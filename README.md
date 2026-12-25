# LiDAR-Camera Calibration Node (Formula Student)

Extrinsic calibration of a **Hesai Pandar40P** LiDAR and a **ZED2i** camera with a checkerboard, for **ROS2 Humble**. The board is found in the LiDAR scan by intensity and size, the pose is refined with Ceres. The calibration is offline, from saved snapshots.

> **Status of the extrinsics.** [`config/extrinsics.yaml`](config/extrinsics.yaml) is the only copy used by the LiDAR and fusion nodes. It is provisional: it was estimated from the cones of the April bag because the May snapshots, all between 2.2 and 3.1 m, do not determine pitch and vertical translation. A new acquisition following the [Recording Protocol](docs/recording_guide.md) is needed.

---

## Project Documentation
This README serves as a quick-start hub. For deep dives into specific topics, refer to our comprehensive documentation:
*   [**Calibration Theory**](docs/calibration_theory.md): Understand the mathematical foundations of Intrinsics ($K$) and Extrinsics ($R, t$).
*   [**Recording Protocol**](docs/recording_guide.md): Critical physical setup and the "Coverage Matrix" strategy for optimal data.
*   [**Intrinsic Calibration**](docs/intrinsic_calibration.md): Step-by-step guide for calibrating the ZED2i before fusion.
*   [**Metrics & Grading**](docs/metrics_guide.md): How to interpret RMSE and validate your results scientifically.

---

## Node Architecture
The calibration node processes pairs of images and point clouds to estimate the extrinsic transformation matrix $T_{\text{lidar}}^{\text{camera}}$.

```mermaid
flowchart TD
    subgraph Input ["Snapshots"]
        PNG["Camera Images - .png"]
        PCD["LiDAR Point Clouds - .pcd"]
        Info["Camera matrix and image size - params.yaml"]
    end

    subgraph Preprocessing ["Sensor Data Preprocessing"]
        subgraph ImageProc ["Camera Pipeline"]
            DetectChess["Find Chessboard Corners - cv::findChessboardCornersSB"]
            Subpixel["Only if SB fails: cv::findChessboardCorners and cv::cornerSubPix"]
        end

        subgraph LidarProc ["LiDAR Pipeline"]
            ROI["Apply 3D ROI Box Filter"]
            Intensity["Filter by Intensity - intensity_segmentation_threshold"]
            Cluster["Euclidean Cluster Extraction - PCL KdTree"]
            PlaneFit["RANSAC Plane Fitting - pcl::SACMODEL_PLANE"]
            PCA["PCA Local Board Coordinate System - ex, ey, normal"]
            DimCheck["Dimension Check - tgt_w, tgt_h with 10% tolerance"]
            Centroid["Optional: Intensity-Weighted Center - use_intensity_refinement"]
            GenCorners["Generate Expected 3D Corner Grid"]
        end
    end

    subgraph Optimization ["Extrinsic Optimization Engine via Ceres"]
        PnP["Multi-Rotation SolvePnP - 4 candidate orientations"]
        PoseRansac["Pose consensus - Every hypothesis is tried"]
        CeresOpt["Ceres Global Non-Linear Solver - Huber Loss, soft prior on a level mounting"]
    end

    subgraph Output ["Calibration Output"]
        Metrics["RMSE, leave-one-out error, uncertainty and coverage warnings"]
        YAML["Save extrinsic results - extrinsics.yaml"]
        Proj["Generate visual verification images - debug/projections/"]
    end

    PNG --> DetectChess
    DetectChess --> Subpixel
    PCD --> ROI
    ROI --> Intensity
    Intensity --> Cluster
    Cluster --> PlaneFit
    PlaneFit --> PCA
    PCA --> DimCheck
    DimCheck -- Pass --> Centroid
    DimCheck -- Fail --> Skip["Skip Frame"]
    Centroid --> GenCorners
    
    Subpixel --> PnP
    GenCorners --> PnP
    PnP --> PoseRansac
    PoseRansac --> CeresOpt
    
    Info --> PnP
    Info --> CeresOpt
    
    CeresOpt --> Metrics
    Metrics --> YAML
    Metrics --> Proj
```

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
    *   Satisfy the **"Coverage Matrix"**: 15-20 poses at 2, 4, 6 and 8 m, at different heights and tilts.
4.  **Output:** Snapshots are saved in `calibration_snapshots_YYYYMMDD_HHMMSS/`.

### Phase 3: Batch Calibration (Offline Mode)
Run the calibration node on your captured snapshots. This mode allows for repeatable, stable optimization.

1.  **Execute Calibration (via Launch file):**
    ```bash
    ros2 launch lidar_camera_calibration calibration.launch.py snapshot_dir:=path/to/your/snapshots/
    ```
2.  **Result:** `output_file` (default `extrinsics.yaml`, in the current folder) is a ROS parameter file with the matrices, their uncertainty and the errors. The exit code is not zero if the calibration failed.

### Phase 4: Validation
1.  **Read the warnings** at the end of the output: they tell which parameters the snapshots do not determine.
2.  **Check the errors**: use the RMSE and the leave-one-out error, not the residual with offsets. See the [Metrics Guide](docs/metrics_guide.md).
3.  **Look at the projections** in `debug/projections/`.
4.  **Adopt it:** copy the file over `config/extrinsics.yaml` and rebuild, or try it first with
    ```bash
    ros2 launch lidar_camera_fusion fusion_lidar_zero_copy.launch.py extrinsics_file:=$PWD/extrinsics.yaml bag:=<bag>
    ```

---

## Configuration & Parameter Tuning

Parameters are defined in `config/params.yaml`.

### Checkerboard Settings
*   `board_width`: Number of internal corner columns (`10`).
*   `board_height`: Number of internal corner rows (`7`).
*   `square_size`: Physical size of a square side in meters (`0.025`).
*   `board_dimension_width`: Physical board width in meters (`0.386`).
*   `board_dimension_height`: Physical board height in meters (`0.274`).

### LiDAR Preprocessing & ROI
*   `intensity_threshold`: Minimum intensity for checkerboard white squares (`9.0`).
*   `intensity_segmentation_threshold`: Intensity threshold to filter background points (`8.0`).
*   `use_intensity_refinement`: Moves the centre of the board to the intensity-weighted centroid (`false`: on the May snapshots it makes the error larger).
*   `cluster_tolerance`: Max distance between points in Euclidean Clustering (`0.08`).
*   `min_cluster_size` / `max_cluster_size`: Point count limits for the board cluster (`50` / `2000`).
*   `roi_x_min` / `roi_x_max` / `roi_y_min` / `roi_y_max` / `roi_z_min` / `roi_z_max`: 3D bounding box for LiDAR filtering.

### Solver & RANSAC Thresholds (Exposed Runtime Constants)
*   `ransac_plane_distance_threshold`: Max point distance to the plane for RANSAC fit (`0.02` m).
*   `ransac_plane_min_inliers`: Min inliers to accept a plane cluster (`20`).
*   `ransac_pose_rotation_threshold`: Rotation similarity tolerance for snapshot consensus (`0.3` rad).
*   `ransac_pose_translation_threshold`: Translation similarity tolerance for snapshot consensus (`0.3` m).
*   `ransac_pose_min_inliers`: Minimum number of consistent frames for global consensus (`3`).
*   `pnp_max_reprojection_error`: Max reprojection error to accept a candidate snapshot PnP pose (`8.0` px).
*   `horizon_weight`: Weight of the prior on a level mounting (`100.0`). It only decides what the data does not. A very large value (it was `1000000.0`) forces pitch and roll to zero and moves the real tilt into the translation.

---

## Installation & Prerequisites
*   **OS:** Ubuntu 22.04 with ROS2 Humble.
*   **Libraries:** OpenCV, PCL (standard), and Ceres Solver.
    ```bash
    sudo apt install libceres-dev
    ```
*   **Build:**
    ```bash
    colcon build --packages-select lidar_camera_calibration
    ```
