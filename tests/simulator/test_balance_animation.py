"""Case-selection tests for versioned balance robustness animation."""

import pytest
from pidpendulum.simulator.balance_animation import select_robustness_case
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
