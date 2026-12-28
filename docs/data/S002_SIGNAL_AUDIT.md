# S002 physical signal audit and window derivation

Status: candidate WS03 handoff; no qualification decision is made here.

## Purpose and frozen boundary

This audit applies the WS02-frozen protocol with canonical SHA-256
`cd50f54f1b7d907e66ccf333783039a735f355771d7db6a62333c0067d057986` to
the exact 401 S001-retained physical telemetry sources in 23 related acquisition
groups. The machine-readable result is
[`config/datasets/s002_annotated_windows.yaml`](../../config/datasets/s002_annotated_windows.yaml).
The generator verifies every source SHA-256 before parsing and never edits the DVC
archive.

The artifact is `PhysicalDerived`, remains `candidate`, and explicitly contains no
qualification or holdout decision. WS04 must apply the frozen thresholds; counts in
this document are observations, not pass/fail findings.

## Reader, indices, and signal meaning

All retained sources use `blue-jsonl-hardware-signature-v1`. Metadata and final
summary records are audited but do not consume a telemetry index. Every lineage
index is zero-based among telemetry records only, so physical file line numbers can
differ when metadata precedes telemetry.

The audit preserves these distinctions:

| Signal family | Audit provenance | Units/meaning |
| --- | --- | --- |
| `arm_count`, `pendulum_adc` | measured when their raw-validity bits are set | uncalibrated counts |
| logged SI state | estimated when state-validity bits are set | rad and rad/s; not treated as calibrated measurements |
| requested action/bridge | commanded | duty fraction and bridge enum |
| applied action/bridge | applied | duty fraction and bridge enum |
| `battery_v` | measured when its raw-validity bit is set | V |
| physical parameter vector | unavailable: no source-to-parameter binding | cannot satisfy a physical-parameter provenance claim |

No source names a calibration identity. Consequently, the only derived target
contract is `uncalibrated-raw-coordinate-only`: endpoint-minus-initial
`arm_count_delta` and `pendulum_adc_delta`. Logged estimated SI angles may assign a
regime only while valid; they are never promoted to calibrated targets.

## Plant scope and regime annotation

Plant topology is inferred only from explicit immutable acquisition identities.
Names containing `detached` map to `pendulum-detached`; `restrained` or `locked` map
to `pendulum-restrained`; explicit attached/pendulum/free-decay/sensor identities
map to `pendulum-attached`; all others remain `unknown` and are excluded with
lineage. The resulting source dispositions are:

| Plant scope | Sources |
| --- | ---: |
| Pendulum detached | 253 |
| Pendulum attached | 137 |
| Pendulum restrained | 3 |
| Unknown | 8 |

For attached sources, valid estimated pendulum angle applies the frozen balance,
capture, and swing-up edges. A candidate whose full history/horizon cannot support
an unambiguous regime or crossing label is retained as an exclusion rather than
guessed. Detached/restrained sources use `motor-arm-characterization` by precedence.

Each retained candidate also records categorical applied-duty direction, frozen
absolute-duty bin, initial measured-battery half-volt bin, complete-window
battery-voltage provenance, state/parameter provenance, initial regime, crossing
flag, and plant scope. A voltage sequence is `measured` only when every history and
horizon sample has a finite voltage and the battery-validity bit. No duty, voltage,
raw count, ADC value, or estimated state sample is copied into Git.

## Window and no-cross rules

Both horizons use five causal history samples, including the initial boundary. The
5 ms and 100 ms target intervals are selected greedily in stable source order and do
not overlap one another. A candidate is excluded if its history or complete horizon
crosses a tick reset/gap, a release gap longer than 5 ms, a nonmonotonic release or
sample clock, a fault, an invalid raw coordinate, unavailable applied action, an
unknown plant scope, or an invalid attached-pendulum regime estimate. Source and
related-group boundaries are structural because derivation occurs one source at a
time.

The artifact stores exact initial record indices plus history/initial/endpoint
monotonic release times. To avoid a 200 MB repetitive YAML expansion, each
source/horizon uses a deterministic zlib-compressed, base64-encoded big-endian
`IqqqH` block and a small annotation vocabulary. The uncompressed SHA-256 and record
count detect corruption. `decode_window_block()` is the authoritative decoder and
is round-trip tested. History start and endpoint indices derive exactly as
`initial-4` and `initial+horizon_interval_count`.

The current candidate contains 540,881 one-step and 26,917 100 ms windows: 567,409
combined-horizon motor/arm-characterization windows and 389 swing-up windows. No
candidate window could be labeled capture or balance under the frozen validity
rules. Across both horizons the traceable exclusions comprise 224,284 invalid
regime estimates, 35,451 unknown-scope candidates, 8,149 nonmonotonic sample-clock
crossings, 28 over-period release gaps, six tick resets/gaps, four invalid raw
coordinate candidates, and three faulted candidates. WS04 must interpret these
counts against the frozen group, quality, coverage, and validation thresholds.

Group timing summaries use the protocol's nearest-rank 99th percentile over all
member-source sample-minus-release errors; source maxima and boundary issue counts
remain available for diagnosis.

Artifact revision 2 also counts exact scheduled and missing/invalid sample slots by
source and related group. The raw-coordinate contract checks encoder, ADC, battery,
raw-validity history, applied duty, and applied bridge. The calibrated-SI contract
checks all four state coordinates with validity, state-validity history, battery,
applied duty, and applied bridge. Missing fractions use these explicit denominators;
unrecorded scheduled samples inferred from tick/release gaps contribute one missing
slot per required signal and are not double counted. Fractions are not inferred from
window exclusions.

## Reproduction and verification

From the repository root with the DVC archive restored:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.dataset_qualification.audit
pixi run python -m pytest -q tests/data/test_signal_audit.py tests/data/test_window_annotation.py
pixi run check-docs
pixi run check
```

Regenerating to a second path and comparing bytes verifies deterministic output:

```sh
PYTHONPATH=python pixi run python -m pidpendulum.dataset_qualification.audit \
  --output /tmp/s002_annotated_windows.yaml
cmp config/datasets/s002_annotated_windows.yaml /tmp/s002_annotated_windows.yaml
```

The tests cover changed/missing bytes, malformed JSON, unsupported readers,
validity/fault exclusions, resets and gaps, nonmonotonic clocks, regime precedence,
complete-window voltage provenance, exact missingness arithmetic, source-boundary
isolation, raw-target/calibration consistency, exact compressed round trips,
artifact source/group completeness, and raw-byte immutability.

## WS04 handoff and limitations

WS04 receives exact source hashes, field presence, units, provenance, calibration
absence, topology derivation, clock audit, group timing summaries, categorical
coverage annotations, full voltage-sequence provenance, exact group missingness,
exclusions, and reversible window lineage. It must not infer calibration,
physical-parameter bindings, topology for the eight unknown sources, or an
untouched holdout. In particular, many logged SI state fields are estimated and
intermittently invalid; their presence alone is not evidence of calibrated
four-state training targets.

## Revision 2 recovery replay

Revision 1 retained only initial-boundary voltage provenance and field presence, so
WS04 correctly treated complete voltage-sequence and group missingness evidence as
unavailable. Revision 2 rereads the same hash-verified immutable JSONL bytes and
adds the complete-window and exact group calculations above. No protocol threshold,
raw record, window-selection rule, inspection state, or holdout status changed.

The replay also checks inventory configuration references and metadata fields that
could identify a physical-parameter profile. None of the 401 sources contains a
complete source-specific binding, so repository-wide present-day model values are
not retroactively attached to historical acquisitions.
