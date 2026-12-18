"""Selection and timebase tests for completed-result swing-up animation."""

import pytest
from pidpendulum.simulator.swing_up_animation import frame_indices, select_case


def test_select_case_requires_unique_matching_sweep_coordinates():
    """Prevent rendering a silently incorrect duty/gain trajectory."""
    payload = {
        "cases": [
            {
                "summary": {"duty_limit": 0.25, "arm_position_gain": 0.4},
                "trace": [],
            }
        ]
    }
    assert select_case(payload, 0.25, 0.4) is payload["cases"][0]
    with pytest.raises(ValueError):
        select_case(payload, 0.35, 0.4)


def test_frame_indices_preserve_playback_rate_and_final_state():
    """Protect real-time playback duration and inclusion of the terminal sample."""
    indices = frame_indices(
        trace_length=4000, source_period_s=0.005, frames_per_second=10
    )
    assert indices[:3] == (0, 20, 40)
    assert indices[-1] == 3999
