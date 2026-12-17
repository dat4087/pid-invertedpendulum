"""Canonical JSON-lines replay helpers for deterministic regression.

Replay reconstructs versioned boundary contracts rather than treating JSON
floats as a second schema. ``from_wire`` rejects unsupported contract versions,
invalid modes, and invalid action ranges before records reach an algorithm.
"""

import json

from pidpendulum.contracts import Action, RawSample


def replay_records(path):
    """Yield raw/applied pairs in file order without reconstructing timing.

    Full estimator/controller replay will later also consume release timestamps
    and reset/checkpoint events. This Phase 2 helper proves lossless boundary
    round trips for the stateless smoke pipeline.
    """
    with path.open() as stream:
        for line in stream:
            record = json.loads(line)
            yield (
                RawSample.from_wire(bytes.fromhex(record["raw_sample_wire"])),
                Action.from_wire(bytes.fromhex(record["applied_action_wire"])),
            )
