"""
Random heightfield terrain for rough ground (gravel/grass) simulation.
"""
from typing import Optional

import numpy as np
import pybullet as p


def create_rough_terrain(
    num_rows: int = 100,
    num_cols: int = 100,
    height_scale: float = 0.03,
    mesh_scale: float = 0.05,
    lateral_friction: float = 1.0,
    spinning_friction: float = 0.5,
    seed: Optional[int] = None,
) -> int:
    """
    Create a random heightfield collision shape for uneven ground.

    Args:
        num_rows: Heightfield grid rows.
        num_cols: Heightfield grid columns.
        height_scale: Max random height in meters (e.g. 0.03 = 3 cm).
        mesh_scale: Spacing between height samples in meters.
        lateral_friction: Ground lateral friction (0.8--1.5 for sim-to-real).
        spinning_friction: Rotational friction at contact.
        seed: Optional RNG seed for reproducibility.

    Returns:
        Body ID of the terrain multi-body (mass 0 = static).
    """
    if seed is not None:
        np.random.seed(seed)

    height_data = np.random.uniform(0, height_scale, size=num_rows * num_cols)

    terrain_shape = p.createCollisionShape(
        shapeType=p.GEOM_HEIGHTFIELD,
        meshScale=[mesh_scale, mesh_scale, 1.0],
        numHeightfieldRows=num_rows,
        numHeightfieldColumns=num_cols,
        heightfieldData=height_data,
    )

    terrain_id = p.createMultiBody(0, terrain_shape)
    p.resetBasePositionAndOrientation(terrain_id, [0, 0, 0], [0, 0, 0, 1])

    p.changeDynamics(
        terrain_id,
        -1,
        lateralFriction=lateral_friction,
        spinningFriction=spinning_friction,
    )

    return terrain_id
