# Evaluation

Reserved for offline numerical metrics and reports.

Inputs: estimated maps/trajectories, metadata and separately supplied truth.
Outputs: metrics/plots under ignored results/ or external storage.

Start with observed geometry error/coverage, processed/dropped scans, runtime
and map size. Score pose error only for independently estimated trajectories.
Document units, time association, coordinate alignment and pose-source mode.
Do not feed evaluation alignment back into mapping.

Test identity and deliberately displaced analytic cases. Estimated-mode mapping
must produce unchanged output when evaluation truth is removed or perturbed.
