# Development sprints

Sprints coordinate multi-workstream changes under the
[Work Planning Policy](../../docs/development/WORK_PLANNING_POLICY.md). They are
planning and delivery records, not evidence that a model or controller is
qualified.

Allocate directories sequentially as `SNNN-short-name/`. Use the
[sprint template](../../docs/templates/SPRINT_TEMPLATE.md), and create separate
files from the
[workstream template](../../docs/templates/WORKSTREAM_TEMPLATE.md) when tasks are
delegated independently or run in parallel.

[`Registry.yaml`](Registry.yaml) is the minimal allocation index. Allocate its
`next_id`, advance that field in the same change, and record sprint ID, title,
path, owner role, and status. The registry prevents collisions; it is not a
lifecycle database or an authorization mechanism.

The canonical agent prompt for a delegated workstream lives in that workstream's
`Agent prompt` section. Do not rely on conversational history as the only scope
record. Completed and rejected sprint directories remain so decisions and negative
evidence remain discoverable.
