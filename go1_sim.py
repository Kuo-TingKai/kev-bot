"""
Go1 Sim-to-Real: domain randomization, sensor noise, action delay, torque limits.
Uses PyBullet built-in robot (e.g. r2d2) when go1.urdf is not available.
"""
from typing import List, Optional, Tuple

import numpy as np
import pybullet as p
import pybullet_data


# Unitree Go1 approximate specs
GO1_MAX_TORQUE_NM = 23.7
GO1_CONTROL_HZ = 50
PHYSICS_HZ = 240
CONTROL_STEP_RATIO = PHYSICS_HZ // GO1_CONTROL_HZ  # 4 steps per control update


class Go1SimToReal:
    """
    PyBullet simulation with Sim-to-Real optimizations:
    - Domain randomization (friction, inertia, CoM)
    - Noisy observations (IMU/encoder-like)
    - Action delay buffer
    - Torque limit and control frequency matching
    """

    def __init__(
        self,
        gui: bool = True,
        robot_urdf: str = "r2d2.urdf",
        start_pos: Optional[List[float]] = None,
        max_torque: float = GO1_MAX_TORQUE_NM,
        control_step_ratio: int = CONTROL_STEP_RATIO,
        latency_steps: int = 4,
    ):
        self._client = p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)

        self._plane_id: Optional[int] = None  # set by caller if using plane
        self._robot_id = p.loadURDF(
            robot_urdf,
            start_pos or [0, 0, 0.5],
            p.getQuaternionFromEuler([0, 0, 0]),
        )

        self._max_torque = max_torque
        self._control_step_ratio = control_step_ratio
        self._latency_steps = latency_steps
        self._step_counter = 0
        self._action_history: List[float] = []

        # Foot links (r2d2 placeholder; use Go1 URDF indices if available)
        self._num_joints = p.getNumJoints(self._robot_id)
        self._foot_indices = self._infer_foot_indices()

    def _infer_foot_indices(self) -> List[int]:
        """Infer foot/contact link indices from joint count (placeholder)."""
        # r2d2: last 4 links; Go1: [3, 7, 11, 15]
        if self._num_joints >= 4:
            return list(range(max(0, self._num_joints - 4), self._num_joints))
        return list(range(self._num_joints))

    @property
    def robot_id(self) -> int:
        return self._robot_id

    @property
    def num_joints(self) -> int:
        return self._num_joints

    def set_plane_id(self, plane_id: int) -> None:
        """Set terrain/plane body ID for friction randomization."""
        self._plane_id = plane_id

    def apply_domain_randomization(self) -> None:
        """
        Domain randomization: ground friction, link inertia scaling.
        Call once per reset (or at init).
        """
        # Ground friction (if using a plane/terrain)
        if self._plane_id is not None:
            friction = float(np.random.uniform(0.5, 1.2))
            p.changeDynamics(self._plane_id, -1, lateralFriction=friction)

        # Per-link inertia randomization (~10%)
        for i in range(self._num_joints):
            info = p.getDynamicsInfo(self._robot_id, i)
            curr_inertia = np.array(info[2])
            new_inertia = curr_inertia * np.random.uniform(0.9, 1.1, size=3)
            p.changeDynamics(
                self._robot_id, i, localInertiaDiagonal=new_inertia
            )

        # Base CoM offset not used: localInertiaPosition not in PyBullet 4.x API

    def optimize_foot_friction(self) -> None:
        """Set foot contact params for rough terrain (spin/roll friction)."""
        for foot_idx in self._foot_indices:
            p.changeDynamics(
                self._robot_id,
                foot_idx,
                lateralFriction=1.2,
                spinningFriction=0.5,
                rollingFriction=0.01,
                restitution=0.2,
            )

    def get_noisy_observation(self) -> Tuple[np.ndarray, Tuple]:
        """
        Observation with Gaussian noise and quantization (encoder-like).
        Returns (position_3d, orientation_quat).
        """
        pos, orn = p.getBasePositionAndOrientation(self._robot_id)
        noise = np.random.normal(0, 0.002, 3)
        raw_pos = np.array(pos, dtype=np.float64) + noise
        quantized_pos = np.round(raw_pos, 3)
        return quantized_pos, orn

    def send_velocity_commands(self, target_velocities: List[float]) -> None:
        """
        Apply velocity control with delay buffer and 50 Hz update.
        target_velocities: one value per joint (or broadcast if length 1).
        """
        self._step_counter += 1
        n = self._num_joints
        if len(target_velocities) == 1:
            target_velocities = [target_velocities[0]] * n
        self._action_history.append(target_velocities[:n])

        if len(self._action_history) > self._latency_steps:
            delayed = self._action_history.pop(0)
            if self._step_counter % self._control_step_ratio == 0:
                for j in range(n):
                    p.setJointMotorControl2(
                        bodyIndex=self._robot_id,
                        jointIndex=j,
                        controlMode=p.VELOCITY_CONTROL,
                        targetVelocity=delayed[j],
                        force=self._max_torque,
                    )

        p.stepSimulation()

    def disconnect(self) -> None:
        p.disconnect(self._client)
