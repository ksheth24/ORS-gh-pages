# Launch composition

Reserved for experiment launch files; none are implemented yet.

Start stinger_sim once, then include parameterized Stinger spawn/bridge bringup
twice. Do not include vehicle_sim.launch.py twice: it currently starts a world,
bridges and localization for one fixed tug.

Keep reusable fixes upstream. When implementing the first launch, add one small
ROS package with explicit launch/config installation. Do not create a package
per robot or require the exploratory Torch/GTSAM modules for launch code.
