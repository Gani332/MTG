# ORKAR SLAM Pipeline

An offline multi-robot SLAM pipeline built around a distributed Gaussian Belief Propagation (GBP) back-end. Each robot independently builds a local pose graph from RGB-D visual odometry, wheel odometry, and intra-robot loop closures. The per-robot graphs are then fused into a joint factor graph using inter-robot AprilTag and visual loop-closure constraints, which GBP optimises by passing belief messages across robots iteratively until the graph converges to a globally consistent set of trajectories. Ground-truth evaluation uses PhaseSpace motion-capture trajectories.

The pipeline is designed to work with any number of robots and any trajectory pattern. The concentric circle sequences (S1) and lawnmower sequences (S2–S4) from the ORKAR benchmark are used as reference examples throughout this README, but the pipeline is not specific to them.

## Directory Structure

```
SLAM/
├── config/
│   ├── config.yaml             # Central pipeline configuration
│   └── config_s2a.yaml         # Example per-sequence configuration
│
├── scripts/
│   ├── slam_pipeline.py        # Main multi-robot SLAM pipeline
│   ├── gbp_optimizer.py        # Gaussian Belief Propagation solver
│   ├── evaluate.py             # Trajectory evaluation (ATE/RPE)
│   ├── extract_bag.py          # ROS1 .bag sensor data extractor
│   ├── detect_tags.py          # Offline AprilTag detector
│   ├── place_recognition.py    # CosPlace visual loop closure
│   └── resolve_yaw.py          # AprilTag yaw disambiguation
│
├── gt_data/
│   └── <sequence_name>/
│       └── raw/
│           ├── mocap.bag       # PhaseSpace ground-truth recording
│           └── mocap.txt       # Extracted TUM ground-truth poses
│
├── robot_data/
│   ├── <sequence_name>.bag     # Raw robot ROS bag recordings
│   └── extracted_data/         # Extracted RGB-D, LiDAR, odom, tags
│
└── slam_output/
    └── <sequence_name>/        # Trajectory estimates and output plots
```

## Setup

```bash
cd SLAM
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

All scripts should be run from the `SLAM/` root directory.

---

## Workflows

### 1. Extract sensor data (`scripts/extract_bag.py`)

**Robot data:**
```bash
python3 scripts/extract_bag.py --bag robot_data/<sequence>.bag
```

**Ground truth only:**
```bash
python3 scripts/extract_bag.py --bag gt_data/<sequence>/raw/mocap.bag --mocap-only
```

Options:
- `--bag PATH` — path to source `.bag`
- `--config PATH` — config file (default: `config/config.yaml`)
- `--output DIR` — output directory
- `--mocap-only` — extract only mocap poses

---

### 2. Run the SLAM pipeline (`scripts/slam_pipeline.py`)

The optimizer is set via `optimizer:` in `config/config.yaml`:
- `"gbp"` — Gaussian Belief Propagation (distributed message passing)
- `"lm"` — Levenberg-Marquardt (centralised, Open3D)

**Single robot:**
```bash
python3 scripts/slam_pipeline.py --data robot_data/extracted_data/<sequence>/ --no-vis
```

**Multi-robot:**
```bash
python3 scripts/slam_pipeline.py \
  --data robot_data/extracted_data/<robot_0>/ \
         robot_data/extracted_data/<robot_1>/ \
         robot_data/extracted_data/<robot_2>/ \
  --config config/config.yaml --output slam_output/<run_name> --no-vis
```

For example, to run the S1 4-robot concentric sequence:
```bash
python3 scripts/slam_pipeline.py \
  --data robot_data/extracted_data/agv0_concentric_20260514_221746 \
         robot_data/extracted_data/agv1_concentric_20260514_221745 \
         robot_data/extracted_data/agv2_concentric_20260514_221745 \
         robot_data/extracted_data/agv3_concentric_20260514_221745 \
  --config config/config.yaml --output slam_output/s1 --no-vis
```

Options:
- `--data DIR [DIR ...]` — one or more extracted data directories
- `--config PATH` — config file (default: `config/config.yaml`)
- `--output DIR` — output directory (default: `slam_output`)
- `--no-vis` — disable Open3D visualisation GUIs

---

### 3. Evaluate trajectories (`scripts/evaluate.py`)

```bash
python3 scripts/evaluate.py --est slam_output/<run>/robot0_trajectory.txt \
                             --gt gt_data/<sequence>/raw/mocap.txt
```

Options:
- `--est PATH` — estimated trajectory (TUM format)
- `--gt PATH` — ground truth trajectory (TUM format)
- `--config PATH` — config file (default: `config/config.yaml`)
- `--output DIR` — directory for output plots
- `--no-align` — disable Umeyama alignment
