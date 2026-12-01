#!/usr/bin/env python3
"""Decode RRC2020 job 10161 Zarr to engine-neutral CSV inputs.

No physics engine is imported here. All five C++ experiments can read the same files.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import zarr


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    root = args.root.resolve()
    inputs = root / "inputs"
    inputs.mkdir(exist_ok=True)
    archive = root / "10161.zip"
    if not archive.is_file():
        raise FileNotFoundError(archive)
    data = zarr.open_group(str(archive), mode="r")
    robot_time = np.asarray(data["timestamp"][:], dtype=np.float64)
    camera_time = np.asarray(data["image_timestamps"][:], dtype=np.float64)
    q = np.asarray(data["observation/position"][:], dtype=np.float64)
    dq = np.asarray(data["observation/velocity"][:], dtype=np.float64)
    torque = np.asarray(data["applied_action/torque"][:], dtype=np.float64)
    desired_torque = np.asarray(data["desired_action/torque"][:], dtype=np.float64)
    desired_position = np.asarray(data["desired_action/position"][:], dtype=np.float64)
    position_kp = np.asarray(data["applied_action/position_kp"][:], dtype=np.float64)
    position_kd = np.asarray(data["applied_action/position_kd"][:], dtype=np.float64)
    object_position = np.asarray(data["object_pose/position"][:], dtype=np.float64)
    object_quaternion = np.asarray(data["object_pose/orientation"][:], dtype=np.float64)
    confidence = np.asarray(data["object_pose/confidence"][:], dtype=np.float64)
    time_index = np.asarray(data["time_index"][:], dtype=np.int64)
    n = len(robot_time)
    if (n < 2 or q.shape != (n, 9) or dq.shape != (n, 9)
            or torque.shape != (n, 9) or desired_torque.shape != (n, 9)
            or desired_position.shape != (n, 9) or position_kp.shape != (n, 9)
            or position_kd.shape != (n, 9) or len(time_index) != n):
        raise ValueError("Unexpected robot record shape")
    if (len(camera_time) != len(object_position)
            or object_position.shape[1] != 3
            or object_quaternion.shape != (len(camera_time), 4)
            or len(confidence) != len(camera_time)):
        raise ValueError("Unexpected camera record shape")
    if not np.all(np.diff(robot_time) > 0) or not np.all(np.diff(camera_time) > 0):
        raise ValueError("Timestamps are not strictly increasing")
    if not (np.isfinite(q).all() and np.isfinite(dq).all() and
            np.isfinite(torque).all() and np.isfinite(desired_torque).all()):
        raise ValueError("Robot record contains nonfinite values")
    active = np.isfinite(desired_position)
    if not (np.isfinite(position_kp[active]).all()
            and np.isfinite(position_kd[active]).all()):
        raise ValueError("Active position controller has nonfinite gains")
    camera_start = int(np.searchsorted(camera_time, robot_time[0], side="left"))
    robot_start = int(np.searchsorted(robot_time, camera_time[camera_start], side="left"))
    if camera_start >= len(camera_time) or robot_start >= n - 1:
        raise ValueError("No overlapping robot/camera observations")
    with (inputs / "robot.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["array_index", "time_index", "timestamp_ms"]
                        + [f"q_{i}" for i in range(9)]
                        + [f"dq_{i}" for i in range(9)]
                        + [f"applied_torque_{i}" for i in range(9)]
                        + [f"desired_torque_{i}" for i in range(9)]
                        + [f"desired_position_{i}" for i in range(9)]
                        + [f"position_kp_{i}" for i in range(9)]
                        + [f"position_kd_{i}" for i in range(9)])
        for i in range(n):
            writer.writerow([i, int(time_index[i]), f"{robot_time[i]:.9f}"]
                            + q[i].tolist() + dq[i].tolist() + torque[i].tolist()
                            + desired_torque[i].tolist() + desired_position[i].tolist()
                            + position_kp[i].tolist() + position_kd[i].tolist())
    with (inputs / "camera.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["camera_index", "timestamp_ms", "x", "y", "z",
                         "qx", "qy", "qz", "qw", "confidence"])
        for i in range(len(camera_time)):
            writer.writerow([i, f"{camera_time[i]:.9f}"]
                            + object_position[i].tolist()
                            + object_quaternion[i].tolist()
                            + [float(confidence[i])])
    metadata = {
        "episode": "RRC2020_phase2_level4_10161",
        "goal": data.attrs.get("goal"),
        "source_metrics": data.attrs.get("metrics"),
        "robot_steps": n,
        "camera_frames": len(camera_time),
        "robot_start_index": robot_start,
        "camera_start_index": camera_start,
        "timestamp_unit": "milliseconds",
        "torque_semantics": "applied_action/torque is the real robot's post-control torque; closed-loop replay recomputes torque from desired action using simulated joint state",
        "closed_loop_control": {
            "pre_and_post_velocity_damping_torque_limit_Nm": 0.396,
            "safety_velocity_damping_per_finger": [0.09, 0.09, 0.05],
            "source": "identified by recomputing applied_action/torque from logged desired action and observations",
        },
        "initial_cube_linear_and_angular_velocity": "not recorded; initialized to zero",
        "initial_cube_position": object_position[camera_start].tolist(),
        "initial_cube_quaternion_xyzw": object_quaternion[camera_start].tolist(),
    }
    (inputs / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
