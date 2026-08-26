# Safety CoDriver Model

`SafetyCoDriverModel` records the safety co-driver view of one frame.

It aggregates:

- highest risk selected from `RiskLedger`
- selected trajectory and trace identifiers
- action output before final output guards
- final output after `ApplyOutputGuards`

It is a debug and observability model. `TrajectoryTrackingTask` builds the
capability-limited candidate output, `SafetyGuardian` records its pre-guard
snapshot, and then records the final output after `ApplyOutputGuards`. It must
not replace `RiskLedger`, `TrajectorySearchTask`, or the public
`GuardianOutput` contract without an explicit migration.
