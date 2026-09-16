# Recording, replay and dataset manifests

Reserved for small configurations and manifests; no bags are included.

Use rosbag2 in the existing stack. Store bags externally or in ignored raw/ and
derived/ directories. Separate observations from evaluation truth. Replay only
allowed inputs, including required TF, with one clock authority. Never replay
command topics into active vehicles.

Each manifest should capture:

- ID, source (simulation/physical/analytic), URI, checksum, duration and provenance.
- Source commits/dirty state, qix revision, image identity and ROS/Gazebo versions.
- Effective experiment configuration, robot IDs, topics/types, QoS and frames.
- Pose-source mode, clock/timestamp conventions and measured offsets if applicable.
- Calibration references/hashes, sensor configuration and data-quality report.
- Simulation world, initial poses and seeds.

D1 first supplies a tiny analytic laser/pose fixture, then a short accepted
Stinger simulation recording. Neither requires hardware repairs. Keep downloads,
weights and generated maps outside ordinary Git history.
