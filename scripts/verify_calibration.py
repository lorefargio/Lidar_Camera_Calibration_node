#!/usr/bin/env python3
"""Prints a readable report of an extrinsics file and flags what should not be trusted."""
import sys

import numpy as np
import yaml

NOMINAL = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)


def mounting_angles(rotation):
    """Pitch, yaw and roll (deg, camera axes) with respect to a perfectly aligned mounting."""
    delta = rotation @ NOMINAL.T
    axis = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
    sine = np.linalg.norm(axis) / 2
    angle = np.arctan2(sine, (np.trace(delta) - 1) / 2)
    return np.degrees(axis / (2 * sine) * angle) if sine > 1e-12 else np.zeros(3)


def main():
    if len(sys.argv) != 2:
        sys.exit('Usage: verify_calibration.py <extrinsics.yaml>')
    with open(sys.argv[1], encoding='utf-8') as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']

    rotation = np.array(params['extrinsic_rotation']).reshape(3, 3)
    translation = np.array(params['extrinsic_translation'])
    problems = []
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-4) or np.linalg.det(rotation) < 0:
        problems.append('extrinsic_rotation is not a rotation matrix')

    pitch, yaw, roll = mounting_angles(rotation)
    print(f'Mounting:    pitch {pitch:.2f}, yaw {yaw:.2f}, roll {roll:.2f} deg')
    print(f'Translation: {np.array2string(translation, precision=4)} m')

    info = params.get('calibration_info', {})
    for key, value in info.items():
        print(f'{key + ":":28s}{value}')

    if 'rmse_px' in info:
        focal = info['camera_matrix'][0]
        rmse = info['rmse_px']
        print(f'\n{rmse:.1f} px are {rmse / focal * 10 * 100:.1f} cm at 10 m')
        if rmse > 5:
            problems.append(f'RMSE of {rmse:.1f} px: calibrate again')
        if info['std_pitch_yaw_roll_deg'][0] > 0.3:
            problems.append('the poses do not determine the pitch: see docs/recording_guide.md')
        if info['rmse_leave_one_out_px'] > 1.5 * rmse:
            problems.append('the result depends on single frames: record more poses')
    for problem in problems:
        print(f'WARNING: {problem}')
    sys.exit(1 if problems else 0)


if __name__ == '__main__':
    main()
