# Dataset manifests

Each manifest defines one immutable dataset revision using content hashes, related
run groups, split roles, inspection state, lineage, exclusions, and permitted uses.
Manifests are Git-tracked even when the data objects are stored through DVC.

S001 owns the initial schema and legacy source inventory. Do not declare existing
inspected evidence to be an untouched holdout.
