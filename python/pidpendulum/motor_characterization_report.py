"""Summarize bounded Blue motor pulses from native JSONL telemetry logs.

The native daemon records many idle samples before and after its one DRIVE
interval. This tool identifies that interval from runtime state and nonzero
requested duty, then reports both driven and final coast-down displacement.
It intentionally reports measured encoder/battery data only; Blue has no motor
current telemetry, so externally observed current must be recorded separately.
"""

import argparse
import dataclasses
import json
import math
from pathlib import Path


@dataclasses.dataclass(frozen=True)
class PulseSummary:
    """Measured outcome of one complete, fault-free native pulse log."""

    label: str
    duty: float
    duration_s: float
    start_count: int
    drive_end_count: int
    final_count: int
    peak_speed_rad_s: float
    minimum_battery_v: float

    @property
    def final_delta_count(self):
        """Return total motion through the final recorded coast-down sample."""
        return self.final_count - self.start_count


def summarize_log(label, path):
    """Validate and reduce one daemon JSONL file to its measured pulse fields."""
    records = [json.loads(line) for line in Path(path).read_text().splitlines()]
    telemetry = [record for record in records if record.get("type") == "telemetry"]
    drive = [
        record
        for record in telemetry
        if record.get("runtime_state") == 2
        and abs(float(record.get("requested_duty", 0.0))) > 0.0
    ]
    if not telemetry or not drive or records[-1].get("type") != "summary":
        raise ValueError(f"{path}: incomplete native pulse log")
    if any(int(record["faults"]) != 0 for record in telemetry):
        raise ValueError(f"{path}: faulted pulse log")
    if not telemetry[-1].get("recipe_complete") or telemetry[-1].get("recipe_aborted"):
        raise ValueError(f"{path}: recipe did not complete normally")

    duty = float(drive[0]["requested_duty"])
    if any(not math.isclose(float(record["requested_duty"]), duty) for record in drive):
        raise ValueError(f"{path}: DRIVE duty changed within pulse")
    return PulseSummary(
        label=label,
        duty=duty,
        duration_s=float(drive[-1]["elapsed_drive_s"]),
        start_count=int(drive[0]["arm_count"]),
        drive_end_count=int(drive[-1]["arm_count"]),
        final_count=int(telemetry[-1]["arm_count"]),
        peak_speed_rad_s=max(
            abs(float(record["arm_velocity_rad_s"])) for record in drive
        ),
        minimum_battery_v=min(float(record["battery_v"]) for record in drive),
    )


def render_markdown(summaries):
    """Render a compact, reviewable table without inventing current data."""
    lines = [
        "| Run | Duty | Drive (s) | Drive counts | Final counts | Final angle | Peak speed | Min battery |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for item in summaries:
        angle_deg = item.final_delta_count * 360.0 / 1080.0
        lines.append(
            f"| {item.label} | {item.duty:+.0%} | {item.duration_s:.3f} | "
            f"{item.drive_end_count - item.start_count:+d} | "
            f"{item.final_delta_count:+d} | {angle_deg:+.1f} deg | "
            f"{item.peak_speed_rad_s:.3f} rad/s | {item.minimum_battery_v:.3f} V |"
        )
    return "\n".join(lines) + "\n"


def main(argv=None):
    """Read LABEL=PATH arguments and write their deterministic Markdown report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", action="append", required=True, metavar="LABEL=PATH")
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    summaries = []
    for specification in arguments.log:
        label, separator, path = specification.partition("=")
        if not separator or not label or not path:
            parser.error("each --log must be LABEL=PATH")
        summaries.append(summarize_log(label, path))
    arguments.output.write_text(render_markdown(summaries))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
