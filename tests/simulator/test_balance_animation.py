"""Case-selection tests for versioned balance robustness animation."""

import pytest
from pidpendulum.simulator.balance_animation import (
    animation_output_format,
    select_robustness_case,
)
from pidpendulum.simulator.balance_evaluation import (
    BalanceRobustnessCase,
    BalanceRobustnessConfig,
)


def test_animation_case_selection_requires_one_stable_identity():
    """Prevent a requested animation from silently displaying another case."""
    selected = BalanceRobustnessCase(case_id="nominal")
    config = BalanceRobustnessConfig(1, "test", (5.0,), (selected,))
    assert select_robustness_case(config, "nominal") is selected
    with pytest.raises(ValueError, match="exactly one"):
        select_robustness_case(config, "missing")


def test_animation_output_suffix_selects_static_or_interactive_renderer():
    """Keep HTML interaction explicit while rejecting misleading extensions."""
    assert animation_output_format("result.gif") == "gif"
    assert animation_output_format("result.HTML") == "html"
    with pytest.raises(ValueError, match="must end"):
        animation_output_format("result.mp4")
