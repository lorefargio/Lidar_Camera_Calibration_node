#!/usr/bin/env python3
import yaml
import numpy as np
import sys

def verify_calibration(yaml_file):
    print("\n" + "="*45)
    print("      CALIBRATION VERIFICATION REPORT")
    print("="*45)

    try:
        with open(yaml_file, 'r') as f:
            data = yaml.safe_load(f)
    except Exception as e:
        print(f"Error loading file: {e}")
        return

    if 'extrinsic_calibration' not in data or 'metrics' not in data:
        print("Error: YAML file does not contain required calibration data.")
        return

    # Extract Data
    R = np.array(data['extrinsic_calibration']['rotation_matrix']).reshape(3,3)
    t = np.array(data['extrinsic_calibration']['translation_vector']).reshape(3,1)
    rmse = data['metrics']['rmse_px']
    max_err = data['metrics']['max_err_px']
    frames = data['metrics']['frames_used']

    # Scoring
    if rmse < 2.0:
        score = "EXCELLENT (Competition Ready)"
        color = "\033[92m" # Green
    elif rmse < 5.0:
        score = "GOOD (Usable)"
        color = "\033[93m" # Yellow
    else:
        score = "POOR (Re-calibrate required)"
        color = "\033[91m" # Red
    reset = "\033[0m"

    print(f"\nRESULTS SUMMARY:")
    print(f"----------------")
    print(f"Overall RMSE: {color}{rmse:.4f} px{reset} -> {score}")
    print(f"Max Error:    {max_err:.4f} px")
    print(f"Frames Used:  {frames}")

    print(f"\nEXTRINSIC PARAMETERS (LiDAR -> Camera):")
    print(f"---------------------------------------")
    print(f"Rotation Matrix R:\n{R}")
    print(f"\nTranslation Vector t (meters):\n{t}")
    
    # Calculate approximate Euler angles (RPY) for human readability
    sy = np.sqrt(R[0,0] * R[0,0] + R[1,0] * R[1,0])
    singular = sy < 1e-6
    if not singular:
        x = np.arctan2(R[2,1] , R[2,2])
        y = np.arctan2(-R[2,0], sy)
        z = np.arctan2(R[1,0], R[0,0])
    else:
        x = np.arctan2(-R[1,2], R[1,1])
        y = np.arctan2(-R[2,0], sy)
        z = 0
    
    rpy_deg = np.degrees([x, y, z])
    print(f"\nRotation Angles (Roll, Pitch, Yaw) degrees:")
    print(f"[{rpy_deg[0]:.2f}, {rpy_deg[1]:.2f}, {rpy_deg[2]:.2f}]")
    print("="*45 + "\n")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python3 verify_calibration.py <results.yaml>")
    else:
        verify_calibration(sys.argv[1])
