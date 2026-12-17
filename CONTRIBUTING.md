# Contributing

## Source documentation standard

Documentation is a required part of every implementation change. Public APIs,
configuration fields, state transitions, safety behavior, units, ownership,
timing, reset behavior, and failure behavior must be described in the source.
Tests must state which behavior they protect and why it matters.

Comments should explain design intent, assumptions, and non-obvious behavior.
Avoid comments that only translate the next statement into English. When code
changes, update its documentation in the same commit.

Run the documentation coverage check and the complete host check before review:

```sh
pixi run check-docs
pixi run check
```

The automated check detects missing Python docstrings and missing native-core
type/test documentation. It cannot establish that prose is correct, so review
must still assess documentation quality.
