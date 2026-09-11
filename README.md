# coop-predictive-slam

Decentralized multi-robot Active Neural SLAM with Graph Neural Network (GNN) spatial coordination for heterogeneous marine surface vessels.

Grounded in **I-GBNet** (Tzes et al., ICRA 2023), **Active Neural SLAM** (Chaplot et al., ICLR 2020), and **Capability-Aware Coordination** (Howell et al., CoRL 2023).

## Architecture

```
coop-predictive-slam/
├── common/             # Types (VesselState, RobotNode, GraphMessage, CandidateAction)
├── envs/               # 2D marine sim, 3-DOF kinematics, dynamic communication graphs E
├── estimation/         # GTSAM factor graph landmark SLAM backend
├── models/             # NeuralSLAM_GNN (spatial message passing + action readout head)
├── planning/           # GNNActivePlanner (cooperative trajectory optimization)
├── scripts/            # Data collection & training entry points
└── data/               # Generated datasets (.npz)
```

## Quickstart

```bash
# Setup virtual environment
uv venv .venv --python 3.12
source .venv/bin/activate
uv pip install -e .

# Run synthetic data collection
python scripts/generate_synthetic_dataset.py
```

## Physical Platforms

- **3-ft ASV (`HULL_3FT` / `gt-bbx`)**: High inertia, elevated sensor mast ($z \approx 0.6\text{ m}$), stable open-water anchor.
- **18-in Stinger Tug (`HULL_18IN` / `stinger-software`)**: Waterline sensor ($z \approx 0.1\text{ m}$), high agility, prone to bow spray at surge $u > 1.0\text{ m/s}$.
