#!/usr/bin/env python3
"""
Main entry: run Go1-style robot on random rough terrain with Trot gait.
Usage:
  python run_sim.py           # GUI, 10 s
  python run_sim.py --direct  # No GUI (headless)
  python run_sim.py --seconds 20
"""
import argparse
import time

import pybullet as p

from gait import get_trot_joint_signals
from go1_sim import Go1SimToReal
from terrain import create_rough_terrain


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Go1 on rough terrain (Trot gait)"
    )
    parser.add_argument(
        "--direct",
        action="store_true",
        help="Use DIRECT mode (no GUI) for headless run",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=10.0,
        help="Simulation duration in seconds (default 10)",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="RNG seed for terrain (optional)",
    )
    args = parser.parse_args()

    gui = not args.direct
    sim = Go1SimToReal(gui=gui)
    # Use random heightfield terrain (no plane)
    terrain_id = create_rough_terrain(
        num_rows=100,
        num_cols=100,
        height_scale=0.03,
        lateral_friction=1.0,
        spinning_friction=0.5,
        seed=args.seed,
    )
    sim.set_plane_id(terrain_id)
    sim.apply_domain_randomization()
    sim.optimize_foot_friction()

    num_joints = sim.num_joints
    steps_per_sec = 240
    total_steps = int(args.seconds * steps_per_sec)

    print("開始在隨機地形行走測試... (Trot 步態)")
    try:
        for i in range(total_steps):
            t = i / float(steps_per_sec)
            signal_a, signal_b = get_trot_joint_signals(
                t, frequency=2.0, amplitude=0.5
            )
            target_velocities = [
                signal_a if j % 2 == 0 else signal_b for j in range(num_joints)
            ]
            sim.send_velocity_commands(target_velocities)

            if gui:
                pos, _ = p.getBasePositionAndOrientation(sim.robot_id)
                p.resetDebugVisualizerCamera(
                    cameraDistance=1.5,
                    cameraYaw=45,
                    cameraPitch=-30,
                    cameraTargetPosition=pos,
                )
            time.sleep(1.0 / steps_per_sec)
    except KeyboardInterrupt:
        pass
    finally:
        sim.disconnect()

    print("模擬結束.")


if __name__ == "__main__":
    main()
