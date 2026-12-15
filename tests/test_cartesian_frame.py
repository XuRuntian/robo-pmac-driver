import numpy as np

from continuum_sdk.control.cartesian_frame import apply_axis_transform


def test_configured_axis_transform_matches_commissioning_frame() -> None:
    np.testing.assert_array_equal(
        apply_axis_transform(np.array([1.0, -2.0, 3.0]), "xzy", (1, -1, 1)),
        [1.0, -3.0, -2.0],
    )
