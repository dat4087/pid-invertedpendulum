"""Contract tests for the shared animation mechanism geometry."""

import pytest
from pidpendulum.simulator.mechanism_visualization import create_mechanism_view


def test_mechanism_view_rejects_nonphysical_dimensions():
    """Prevent any animation from silently drawing zero or negative geometry.

    Validation occurs before the axis is used, so this lightweight sentinel is
    sufficient and avoids constructing a plotting backend during routine tests.
    """
    with pytest.raises(ValueError, match="dimensions must be positive"):
        create_mechanism_view(None, arm_radius_m=0.0, pendulum_length_m=0.135)
