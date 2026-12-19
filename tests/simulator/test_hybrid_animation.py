"""Lightweight output-selection tests for the hybrid trajectory animation."""

import pytest
from pidpendulum.simulator.balance_animation import animation_output_format


def test_hybrid_animation_accepts_only_implemented_output_formats():
    """Prevent a requested hybrid artifact from silently using a wrong writer.

    The hybrid renderer intentionally shares the reviewed suffix contract with
    balance animation: HTML provides interactive pause/scrub controls, while a
    GIF is fixed playback. Other suffixes could imply capabilities the command
    does not implement, so they must fail before a long simulation/render.
    """
    assert animation_output_format("hybrid.html") == "html"
    assert animation_output_format("hybrid.GIF") == "gif"
    with pytest.raises(ValueError, match="must end"):
        animation_output_format("hybrid.mp4")
