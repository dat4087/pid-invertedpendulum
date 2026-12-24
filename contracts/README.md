# Shared control contracts

The C++ definitions under `native/` are authoritative for deployed field names,
meaning, and enum values. The Python definitions mirror them for simulation,
replay, experiment tooling, and golden fixtures.

Contract rules:

- angles are radians, angular rates are radians per second, voltage is volts,
  and time is signed monotonic nanoseconds;
- raw encoder and ADC values remain integer counts until calibration;
- arm position increases in the measured positive encoder direction;
- pendulum position is zero vertically downward, pi upright, and positive in
  the calibrated direction; hardware polarity remains configuration until it
  is measured;
- every sample carries a sequence number and schema version;
- numeric zero is meaningful only when the matching validity flag is set;
- fault flags preserve the reason that a sample or state became unsafe and may
  be combined when more than one fault applies;
- `limit_exceeded` identifies a valid finite state outside a configured physical
  operating envelope, rather than misclassifying it as an invalid sensor;
- `Action.duty` is restricted to `[-1, 1]`, and bridge mode is explicit;
- default construction produces invalid observations and a safe STANDBY action;
- reset behavior belongs to the estimator/controller interface and must clear
  all history before the next deterministic update; and
- Python wire fixtures are explicitly little-endian and must never copy the
  compiler-dependent padding of a native structure.

Changes to fields, units, enum values, or encoding require a schema-version
decision and updates to both native and Python tests.
Adding `limit_exceeded` consumes a previously unused fault-mask bit without
changing any serialized field width or layout, so contract schema version 1 is
retained; older readers preserve the numeric mask even if they cannot name the
new bit.

The backend-independent experiment envelope and manifest schemas are under
`schemas/`. Simulation and Blue may append backend-specific telemetry fields,
but replay always consumes the common versioned wire fields. Both bundle types
use `manifest.json` plus `records.jsonl`, exact-byte SHA-256 hashes, expanded
configuration, provenance, timebase, and outcome metadata.
