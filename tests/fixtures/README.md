# Small offline fixtures

Reserved for deterministic samples/generators; none are created yet.

First fixture: a few laser scans of static obstacles, timestamped sensor poses,
known extrinsics, and separate expected geometry. Include a moving sensor with
delayed message delivery to detect use of latest TF instead of acquisition time.
Add invalid timestamps and missing-frame variants for quality checks.

Commit tiny text fixtures or generator code; keep generated bags outside Git.
Use the same observation/pose contract as the future simulation recording.
