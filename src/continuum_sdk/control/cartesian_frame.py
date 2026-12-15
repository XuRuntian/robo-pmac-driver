from __future__ import annotations

import numpy as np


def apply_axis_transform(
    values: np.ndarray,
    axis_map: str,
    axis_signs: tuple[int, int, int] | list[int],
) -> np.ndarray:
    """Map source XYZ values into the configured robot XYZ order and signs."""
    vector = np.asarray(values, dtype=float)
    if vector.shape != (3,):
        raise ValueError("Cartesian vector must contain exactly three values.")
    mapping = str(axis_map).lower()
    if sorted(mapping) != ["x", "y", "z"]:
        raise ValueError("Cartesian axis map must be a permutation of xyz.")
    signs = np.asarray(axis_signs, dtype=float)
    if signs.shape != (3,) or np.any(np.abs(signs) != 1.0):
        raise ValueError("Cartesian axis signs must contain exactly three values of +1 or -1.")
    indices = np.asarray(["xyz".index(axis) for axis in mapping], dtype=int)
    return vector[indices] * signs
