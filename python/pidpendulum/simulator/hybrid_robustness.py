"""Run and persist the simulation-only hybrid robustness sweep.

The command evaluates the fixed nominal swing-up/capture/balance design against
versioned perturbations. It writes summaries, not controller truth inputs, and
cannot select hardware or authorize motor output.
"""

import argparse
import csv
import dataclasses
import json
import pathlib

from .balance_evaluation import load_upright_observer_config
from .hybrid_evaluation import (
    load_hybrid_config,
    load_hybrid_robustness_config,
    run_hybrid_robustness_evaluation,
)


def write_hybrid_robustness(output_directory, config, robustness, summaries):
    """Create a fresh directory containing machine-readable JSON and CSV."""
    selected = pathlib.Path(output_directory)
    selected.mkdir(parents=True, exist_ok=False)
    payload = {
        "result_schema_version": 1,
        "analysis_id": robustness.analysis_id,
        "nominal_config": dataclasses.asdict(config),
        "robustness_config": dataclasses.asdict(robustness),
        "cases": [dataclasses.asdict(summary) for summary in summaries],
        "interpretation": (
            "Simulation-only sensitivity evidence; acceptance does not authorize "
            "hardware motion or establish statistical confidence."
        ),
    }
    (selected / "hybrid_robustness.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    field_names = ("case_id",) + tuple(
        field.name for field in dataclasses.fields(summaries[0].hybrid)
    )
    with (selected / "hybrid_robustness.csv").open(
        "w", newline="", encoding="utf-8"
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=field_names)
        writer.writeheader()
        for summary in summaries:
            writer.writerow(
                {"case_id": summary.case_id, **dataclasses.asdict(summary.hybrid)}
            )


def main(argv=None):
    """Load versioned inputs, run the native/Python sweep, and write results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=pathlib.Path)
    parser.add_argument("--observer-config", required=True, type=pathlib.Path)
    parser.add_argument("--robustness-config", required=True, type=pathlib.Path)
    parser.add_argument("--controller", choices=("python", "native"), default="python")
    parser.add_argument("--output", required=True, type=pathlib.Path)
    arguments = parser.parse_args(argv)
    config = load_hybrid_config(arguments.config)
    observer = load_upright_observer_config(arguments.observer_config)
    robustness = load_hybrid_robustness_config(arguments.robustness_config)
    summaries = run_hybrid_robustness_evaluation(
        config, observer, robustness, arguments.controller
    )
    write_hybrid_robustness(arguments.output, config, robustness, summaries)
    accepted = sum(summary.hybrid.accepted for summary in summaries)
    print(
        f"OK analysis={robustness.analysis_id} accepted={accepted}/{len(summaries)} "
        f"output={arguments.output}"
    )


if __name__ == "__main__":
    main()
