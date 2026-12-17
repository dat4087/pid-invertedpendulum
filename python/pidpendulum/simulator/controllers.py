"""Safe diagnostic controllers used to verify the simulator pipeline.

These are intentionally not pendulum-control algorithms. They exercise reset,
step, bridge-mode, saturation, logging, and bounded-output behavior before LQR
or swing-up modules exist.
"""

import dataclasses

from pidpendulum.contracts import Action, BridgeMode


class DisabledController:
    """Always request the value-initialized STANDBY action."""

    controller_id = "disabled-v1"

    def reset(self):
        """Satisfy the common lifecycle; this controller has no history."""

    def step(self, state, dt_s):
        """Ignore observation and time because output is unconditionally safe."""
        del state, dt_s
        return Action()


@dataclasses.dataclass
class BoundedDriveController:
    """Apply constant DRIVE for a bounded number of control ticks.

    The native runtime will eventually enforce experiment duration separately;
    this controller-level bound ensures a simulation command cannot continue
    indefinitely because of runner duration. After ``active_ticks`` it returns
    STANDBY, not zero-duty DRIVE.
    """

    duty: float = 0.05
    active_ticks: int = 20
    controller_id: str = "bounded-drive-v1"

    def __post_init__(self):
        if not -1.0 <= self.duty <= 1.0:
            raise ValueError("duty must be in [-1, 1]")
        if self.active_ticks < 0:
            raise ValueError("active_ticks must be nonnegative")
        self.reset()

    def reset(self):
        """Restart the bounded pulse deterministically at tick zero."""
        self._ticks = 0

    def step(self, state, dt_s):
        """Return the next held action; plant state is deliberately unused."""
        del state
        if dt_s <= 0.0:
            raise ValueError("controller interval must be positive")
        active = self._ticks < self.active_ticks
        self._ticks += 1
        if not active:
            return Action()
        return Action(bridge_mode=BridgeMode.DRIVE, duty=self.duty)
