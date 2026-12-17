# Repository instructions for coding agents

These instructions apply to the entire repository.

## Documentation is part of implementation

All new or modified source and test files must be thoroughly documented before
work is reported complete.

- Document every public class, structure, function, configuration field, and
  state transition.
- Explain safety assumptions, units, ownership, timing, reset behavior, and
  failure behavior wherever they affect correct use.
- Each test must explain the behavior it protects, why that behavior matters,
  and any non-obvious setup or assertion.
- Comments must explain intent and reasoning rather than merely restating the
  syntax of the following line.
- Internal helpers require documentation when their contract or purpose is not
  immediately obvious.
- Review comments whenever behavior changes; stale documentation is a defect.
- Run `pixi run check-docs` and `pixi run check` before reporting completion.

Documentation coverage checks enforce the presence of expected documentation,
but they cannot assess accuracy or usefulness. The final review must therefore
include a deliberate source-comment and docstring review.
