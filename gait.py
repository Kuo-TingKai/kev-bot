"""
Trot gait: diagonal leg pairs in phase, for quadruped walking on rough terrain.
"""
from typing import Tuple

import numpy as np


def get_trot_joint_signals(
    t: float,
    frequency: float = 2.0,
    amplitude: float = 0.5,
) -> Tuple[float, float]:
    """
    Simple sinusoidal Trot: phase_a for diagonal A (e.g. left-front + right-rear),
    phase_b for diagonal B (right-front + left-rear), 180° out of phase.

    Args:
        t: Time in seconds.
        frequency: Step frequency in Hz.
        amplitude: Scale of velocity command.

    Returns:
        (signal_a, signal_b) for the two diagonal leg groups.
    """
    phase_a = np.sin(2 * np.pi * frequency * t) * amplitude
    phase_b = np.sin(2 * np.pi * frequency * t + np.pi) * amplitude
    return float(phase_a), float(phase_b)
