#!/usr/bin/env python3
"""
RGB-D + LiDAR SLAM Pipeline (Open3D)
======================================
Offline multi-sensor SLAM using Open3D. Fuses RGB-D visual odometry with
2D LiDAR scan matching in a unified pose graph, producing a 3D
reconstruction and an optional 2D occupancy grid map.

Pipeline stages:
    1. Load RGB-D pairs + camera intrinsics + 2D LiDAR scans
    2. Frame-to-frame RGB-D odometry (optionally seeded by wheel odom)
    3. 2D LiDAR ICP scan matching (additional pose graph constraints)
    4. Keyframe-based pose graph construction (visual + LiDAR edges)
    5. Loop closure detection
    6. Global pose graph optimisation
    7. TSDF integration → dense point cloud & mesh
    8. 2D occupancy grid generation from LiDAR
    9. Save trajectory (TUM format), 3D model, and 2D map

Usage:
    python slam_pipeline.py                          # uses config.yaml
    python slam_pipeline.py --data robot_data/extracted_data/   # override data dir
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import yaml
from tqdm import tqdm


# ---------------------------------------------------------------------------
# Data loading
# ---------------------------------------------------------------------------

def load_intrinsics(data_dir, cfg):
    """Load camera intrinsics from extracted JSON or config defaults."""
    json_path = os.path.join(data_dir, "camera_intrinsics.json")
    if os.path.isfile(json_path):
        with open(json_path) as f:
            info = json.load(f)
        intrinsic = o3d.camera.PinholeCameraIntrinsic(
            info["width"], info["height"],
            info["fx"], info["fy"], info["cx"], info["cy"]
        )
        print(f"  Intrinsics from {json_path}")
    else:
        cam = cfg["camera"]
        intrinsic = o3d.camera.PinholeCameraIntrinsic(
            cam["width"], cam["height"],
            cam["fx"], cam["fy"], cam["cx"], cam["cy"]
        )
        print("  Intrinsics from config defaults")

    print(f"    {intrinsic.width}×{intrinsic.height}  "
          f"fx={intrinsic.intrinsic_matrix[0,0]:.1f}  "
          f"fy={intrinsic.intrinsic_matrix[1,1]:.1f}")
    return intrinsic


def load_associations(data_dir):
    """Load associations.txt → list of (rgb_path, depth_path, timestamp)."""
    assoc_path = os.path.join(data_dir, "associations.txt")
    if not os.path.isfile(assoc_path):
        print(f"  ✗  associations.txt not found in {data_dir}")
        print(f"     Run extract_bag.py first to generate it.")
        return []

    pairs = []
    with open(assoc_path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.strip().split()
            if len(parts) < 4:
                continue
            rgb_ts = float(parts[0])
            rgb_file = os.path.join(data_dir, parts[1])
            depth_file = os.path.join(data_dir, parts[3])
            # Verify files exist
            if not os.path.isfile(rgb_file):
                print(f"  ⚠  Missing RGB: {rgb_file} — skipping pair")
                continue
            if not os.path.isfile(depth_file):
                print(f"  ⚠  Missing depth: {depth_file} — skipping pair")
                continue
            pairs.append((rgb_file, depth_file, rgb_ts))
    return pairs


def load_wheel_odom(data_dir):
    """Load wheel odometry as dict {timestamp → 4×4 pose}."""
    odom_path = os.path.join(data_dir, "odom.txt")
    if not os.path.isfile(odom_path):
        print("  ⚠  odom.txt not found — wheel odom prior disabled.")
        return None

    from scipy.spatial.transform import Rotation
    poses = {}
    with open(odom_path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.strip().split()
            if len(parts) < 8:
                continue
            ts = float(parts[0])
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = (float(parts[4]), float(parts[5]),
                                float(parts[6]), float(parts[7]))
            R = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3] = [tx, ty, tz]
            poses[ts] = T

    if not poses:
        print("  ⚠  odom.txt is empty — wheel odom prior disabled.")
        return None

    return poses


def make_rgbd(rgb_path, depth_path, depth_scale, depth_trunc, convert_rgb_to_intensity=True):
    """Create an Open3D RGBDImage from file paths."""
    color = o3d.io.read_image(rgb_path)
    depth = o3d.io.read_image(depth_path)
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color, depth,
        depth_scale=1.0 / depth_scale,   # Open3D expects depth_scale = 1/factor
        depth_trunc=depth_trunc,
        convert_rgb_to_intensity=convert_rgb_to_intensity
    )
    return rgbd


def load_orb_trajectory(trajectory_path):
    """
    Load ORB-SLAM trajectory file.
    Returns:
        dict: mapping timestamp (float) -> 4x4 pose matrix (np.ndarray)
    """
    traj = {}
    if not os.path.isfile(trajectory_path):
        print(f"  ⚠  ORB-SLAM trajectory file not found: {trajectory_path}")
        return traj
    
    from scipy.spatial.transform import Rotation
    with open(trajectory_path, 'r') as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            parts = line.split()
            if len(parts) < 8:
                continue
            ts = float(parts[0])
            tx, ty, tz = float(parts[1]), float(parts[2]), float(parts[3])
            qx, qy, qz, qw = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
            T[:3, 3] = [tx, ty, tz]
            traj[ts] = T
    return traj


def get_nearest_pose(traj_dict, ts, max_diff=0.5):
    if not traj_dict:
        return None
    times = np.array(list(traj_dict.keys()))
    diffs = np.abs(times - ts)
    idx = np.argmin(diffs)
    if diffs[idx] < max_diff:
        return traj_dict[times[idx]]
    return None


def scale_orb_trajectory(orb_trajectory, odom_dict, kf_timestamps):
    """
    Automatically scales the arbitrary monocular ORB-SLAM trajectory to match 
    the metric scale of the wheel odometry.
    """
    if not orb_trajectory or not odom_dict or len(kf_timestamps) < 2:
        return orb_trajectory
        
    orb_times = list(orb_trajectory.keys())
    t_min = min(orb_times)
    t_max = max(orb_times)
    
    # Filter keyframes to only those within the active ORB-SLAM tracking range
    valid_kf_ts = [ts for ts in kf_timestamps if t_min <= ts <= t_max]
    if len(valid_kf_ts) < 2:
        return orb_trajectory
        
    total_dist_orb = 0.0
    total_dist_wheel = 0.0
    
    # 1. Compute total distance in ORB-SLAM trajectory
    prev_pose = None
    for ts in valid_kf_ts:
        p = get_nearest_pose(orb_trajectory, ts)
        if p is not None:
            if prev_pose is not None:
                total_dist_orb += np.linalg.norm(p[:3, 3] - prev_pose[:3, 3])
            prev_pose = p
            
    # 2. Compute total distance in wheel odometry
    prev_wheel = None
    for i in range(len(valid_kf_ts) - 1):
        rel = get_odom_prior(odom_dict, valid_kf_ts[i], valid_kf_ts[i+1])
        if prev_wheel is None:
            prev_wheel = np.eye(4)
        curr_wheel = prev_wheel @ rel
        total_dist_wheel += np.linalg.norm(curr_wheel[:3, 3] - prev_wheel[:3, 3])
        prev_wheel = curr_wheel
        
    if total_dist_orb > 1e-5:
        scale = total_dist_wheel / total_dist_orb
        print(f"  -> Monocular scale alignment: ORB-SLAM distance = {total_dist_orb:.2f}, Wheel distance = {total_dist_wheel:.2f}. Scaling ORB-SLAM by {scale:.4f}")
        
        # Apply scaling to all translations in the trajectory dict
        scaled_trajectory = {}
        for ts, T in orb_trajectory.items():
            T_scaled = T.copy()
            T_scaled[:3, 3] *= scale
            scaled_trajectory[ts] = T_scaled
        return scaled_trajectory
        
    return orb_trajectory




def get_odom_prior(odom_dict, ts_src, ts_tgt):
    """Get relative transform between two timestamps from wheel odom."""
    if odom_dict is None:
        return np.eye(4)

    odom_times = np.array(sorted(odom_dict.keys()))

    def nearest_pose(ts):
        idx = np.argmin(np.abs(odom_times - ts))
        return odom_dict[odom_times[idx]]

    T_src = nearest_pose(ts_src)
    T_tgt = nearest_pose(ts_tgt)
    
    # Open3D expects target_to_source transform: T_src^{-1} @ T_tgt
    T_rel_ros = np.linalg.inv(T_src) @ T_tgt

    # Convert relative transform from ROS (X-forward) to Camera (Z-forward)
    # P_cam = T_ros_to_cam @ P_ros
    T_ros_to_cam = np.array([
        [ 0, -1,  0,  0],
        [ 0,  0, -1,  0],
        [ 1,  0,  0,  0],
        [ 0,  0,  0,  1]
    ])
    T_cam_to_ros = np.linalg.inv(T_ros_to_cam)
    
    T_rel_cam = T_ros_to_cam @ T_rel_ros @ T_cam_to_ros
    return T_rel_cam
def project_to_se2(T):
    """Directly project a 3D transformation in camera optical frame to planar 2D SE(2) (X-Z plane)."""
    # Extract the X-Z submatrix
    R_xz = np.array([
        [T[0, 0], T[0, 2]],
        [T[2, 0], T[2, 2]]
    ])
    
    # Run SVD to get the closest 2D rotation matrix in SO(2)
    U, _, Vt = np.linalg.svd(R_xz)
    R_SO2 = U @ Vt
    if np.linalg.det(R_SO2) < 0:
        R_SO2[:, 1] *= -1
        
    T_proj = np.eye(4)
    # Assign the 2D rotation back
    T_proj[0, 0] = R_SO2[0, 0]
    T_proj[0, 2] = R_SO2[0, 1]
    T_proj[2, 0] = R_SO2[1, 0]
    T_proj[2, 2] = R_SO2[1, 1]
    
    # Assign the 2D translation (X and Z)
    T_proj[0, 3] = T[0, 3]
    T_proj[2, 3] = T[2, 3]
    T_proj[1, 3] = 0.0  # Force zero vertical translation (Y)
    
    return T_proj


# ---------------------------------------------------------------------------
# Odometry
# ---------------------------------------------------------------------------

def load_dist_coeffs(data_dir):
    """Load camera distortion coefficients from camera_intrinsics.json."""
    json_path = os.path.join(data_dir, "camera_intrinsics.json")
    if os.path.isfile(json_path):
        with open(json_path) as f:
            info = json.load(f)
        d = info.get("D", [0, 0, 0, 0, 0])
        return np.array(d[:5], dtype=np.float64)
    return np.zeros(5)


def _odom_information(dist):
    """6×6 information matrix for a wheel-odom edge, scaled by distance traveled."""
    sigma_t = max(0.02 * dist + 0.005, 0.005)  # 2% of dist + 5mm floor
    sigma_r = max(0.05 * dist + 0.02, 0.02)    # equivalent for rotation
    info = np.eye(6)
    info[:3, :3] *= min(1.0 / sigma_t ** 2, 500.0)
    info[3:, 3:] *= min(1.0 / sigma_r ** 2, 200.0)
    return info


def _select_keyframes_adaptive(pairs, odom_dict, min_dist=0.15,
                                min_angle_deg=15.0, max_interval=60):
    """Select keyframe indices based on distance/angle traveled from wheel odometry.

    Falls back to a fixed interval when odom is unavailable.
    """
    if not pairs:
        return []
    if odom_dict is None:
        return list(range(0, len(pairs), 30))

    odom_times = np.array(sorted(odom_dict.keys()))

    def nearest_odom_pose(ts):
        idx = np.searchsorted(odom_times, ts, side="left")
        if idx == 0:
            return odom_dict[odom_times[0]]
        if idx >= len(odom_times):
            return odom_dict[odom_times[-1]]
        before, after = odom_times[idx - 1], odom_times[idx]
        chosen = after if abs(after - ts) < abs(before - ts) else before
        return odom_dict[chosen]

    kf_indices = [0]
    last_kf_pose = nearest_odom_pose(pairs[0][2])
    min_angle = np.radians(min_angle_deg)

    for i in range(1, len(pairs)):
        curr_pose = nearest_odom_pose(pairs[i][2])
        rel = np.linalg.inv(last_kf_pose) @ curr_pose
        dist = np.linalg.norm(rel[:3, 3])
        angle = np.arccos(np.clip((np.trace(rel[:3, :3]) - 1) / 2, -1, 1))

        frames_since = i - kf_indices[-1]
        if dist >= min_dist or angle >= min_angle or frames_since >= max_interval:
            kf_indices.append(i)
            last_kf_pose = curr_pose

    return kf_indices


def compute_pairwise_odometry_orb(source_rgbd, target_rgbd, intrinsic, cfg,
                                   init_transform=None, dist_coeffs=None):
    """
    Compute pairwise visual odometry using OpenCV ORB features + solvePnPRansac.
    Extremely robust, handles upside-down roll, and has a very high tracking success rate.
    """
    if init_transform is None:
        init_transform = np.eye(4)
        
    # Extract raw numpy arrays
    src_rgb = np.asarray(source_rgbd.color)
    tgt_rgb = np.asarray(target_rgbd.color)
    src_depth = np.asarray(source_rgbd.depth)
    
    # Convert color images to uint8 grayscale if necessary
    if src_rgb.dtype != np.uint8:
        src_rgb = (src_rgb * 255).astype(np.uint8)
    if tgt_rgb.dtype != np.uint8:
        tgt_rgb = (tgt_rgb * 255).astype(np.uint8)
        
    if len(src_rgb.shape) == 3:
        src_gray = cv2.cvtColor(src_rgb, cv2.COLOR_RGB2GRAY)
        tgt_gray = cv2.cvtColor(tgt_rgb, cv2.COLOR_RGB2GRAY)
    else:
        src_gray = src_rgb
        tgt_gray = tgt_rgb
        
    # Extract camera intrinsic parameters
    fx = intrinsic.intrinsic_matrix[0, 0]
    fy = intrinsic.intrinsic_matrix[1, 1]
    cx = intrinsic.intrinsic_matrix[0, 2]
    cy = intrinsic.intrinsic_matrix[1, 2]
    camera_matrix = np.array([
        [fx, 0, cx],
        [0, fy, cy],
        [0, 0,  1]
    ], dtype=np.float64)
    if dist_coeffs is None:
        dist_coeffs = np.zeros(5)
    
    # 1. ORB Keypoint Extraction
    orb = cv2.ORB_create(nfeatures=1000)
    kp1, des1 = orb.detectAndCompute(src_gray, None)
    kp2, des2 = orb.detectAndCompute(tgt_gray, None)
    
    if des1 is None or des2 is None or len(kp1) < 10 or len(kp2) < 10:
        return False, init_transform, np.eye(6) * 1e-4, 0

    # 2. Keypoint Matching using BFMatcher
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = bf.match(des1, des2)
    
    # Sort matches by distance
    matches = sorted(matches, key=lambda x: x.distance)
    
    # 3. Build 3D-2D Correspondences
    pts3d = []
    pts2d = []
    
    for m in matches:
        # Keypoint in source image
        u1, v1 = kp1[m.queryIdx].pt
        # Keypoint in target image
        u2, v2 = kp2[m.trainIdx].pt
        
        # Look up depth in source image
        col = int(round(u1))
        row = int(round(v1))
        if 0 <= col < src_depth.shape[1] and 0 <= row < src_depth.shape[0]:
            d = src_depth[row, col]
            # Valid depth check (meters)
            if d > cfg["slam"]["min_depth"] and d < cfg["slam"]["max_depth"] and np.isfinite(d):
                # Back-project to 3D in source camera optical frame
                x3d = (u1 - cx) * d / fx
                y3d = (v1 - cy) * d / fy
                z3d = d
                pts3d.append([x3d, y3d, z3d])
                pts2d.append([u2, v2])
                
    if len(pts3d) < 12:
        return False, init_transform, np.eye(6) * 1e-4, 0
        
    pts3d = np.array(pts3d, dtype=np.float64)
    pts2d = np.array(pts2d, dtype=np.float64)
    
    # Solve PnP RANSAC
    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        pts3d, pts2d, camera_matrix, dist_coeffs,
        useExtrinsicGuess=False,
        iterationsCount=100,
        reprojectionError=4.0,
        confidence=0.99,
        flags=cv2.SOLVEPNP_ITERATIVE
    )
    
    if not success or inliers is None or len(inliers) < 8:
        return False, init_transform, np.eye(6) * 1e-4, 0
        
    # Convert rotation vector to rotation matrix
    R_target_to_source, _ = cv2.Rodrigues(rvec)
    T_src_to_tgt = np.eye(4)
    T_src_to_tgt[:3, :3] = R_target_to_source
    T_src_to_tgt[:3, 3] = tvec.flatten()
    
    # Invert to get T_target_to_source (Open3D odometry convention)
    T_tgt_to_src = np.linalg.inv(T_src_to_tgt)
    
    inlier_count = len(inliers)
    inlier_ratio = inlier_count / max(len(pts3d), 1)
    quality = inlier_count * inlier_ratio
    # Translation info: scales with inlier quality; rotation is more tightly constrained
    info = np.eye(6)
    info[:3, :3] *= min(quality * 4.0, 300.0)
    info[3:, 3:] *= min(quality * 20.0, 600.0)

    return True, T_tgt_to_src, info, inlier_count


def compute_pairwise_odometry(source_rgbd, target_rgbd, intrinsic, cfg,
                              init_transform=None, dist_coeffs=None):
    """Compute RGB-D odometry using Open3D dense hybrid (photometric + geometric).

    Uses init_transform (wheel-odom prior) as a warm start so the solver only
    searches locally around the expected pose. This eliminates the blind global
    search that caused ORB PnP to produce multi-metre false positives, and also
    filters false loop-closure candidates: geometrically inconsistent frame pairs
    will fail to align regardless of visual similarity.
    """
    if init_transform is None:
        init_transform = np.eye(4)

    option = o3d.pipelines.odometry.OdometryOption()
    option.depth_diff_max = 0.5
    option.depth_min = cfg["slam"]["min_depth"]
    option.depth_max = cfg["slam"]["max_depth"]

    method_name = cfg["slam"].get("odometry_method", "hybrid")
    if method_name == "color":
        jacobian = o3d.pipelines.odometry.RGBDOdometryJacobianFromColorTerm()
    else:
        jacobian = o3d.pipelines.odometry.RGBDOdometryJacobianFromHybridTerm()

    try:
        success, trans, info = o3d.pipelines.odometry.compute_rgbd_odometry(
            source_rgbd, target_rgbd,
            intrinsic,
            init_transform,
            jacobian,
            option
        )
        if success:
            # Raw hybrid Fisher information can be 100-1000× larger than wheel-odom
            # weights. Normalise so the visual constraint acts as a soft refinement
            # (max diagonal ≈ 150) rather than overriding odometry.
            max_diag = np.max(np.abs(np.diag(info))) + 1e-9
            info = info * (150.0 / max_diag)
            info = np.clip(info, -500.0, 500.0)
            info += np.eye(6) * 1e-3
        return success, trans, info
    except Exception:
        return False, np.eye(4), np.eye(6) * 1e-4


# ---------------------------------------------------------------------------
# 2D LiDAR scan matching
# ---------------------------------------------------------------------------

def load_lidar_scans(data_dir):
    """Load extracted 2D LiDAR scans and metadata.

    Returns:
        scans: list of (timestamp, ranges_array)
        metadata: dict with angle_min, angle_max, etc.
    """
    lidar_dir = os.path.join(data_dir, "lidar")
    meta_path = os.path.join(data_dir, "scan_metadata.json")

    if not os.path.isdir(lidar_dir):
        print("  ⚠  lidar/ directory not found — LiDAR fusion disabled.")
        return [], None

    if not os.path.isfile(meta_path):
        print("  ⚠  scan_metadata.json not found — LiDAR fusion disabled.")
        return [], None

    with open(meta_path) as f:
        metadata = json.load(f)

    scan_files = sorted(
        [fn for fn in os.listdir(lidar_dir) if fn.endswith(".npy")]
    )

    if not scan_files:
        print("  ⚠  No .npy scan files found — LiDAR fusion disabled.")
        return [], None

    scans = []
    for fn in scan_files:
        ts = float(fn.replace(".npy", ""))
        ranges = np.load(os.path.join(lidar_dir, fn))
        scans.append((ts, ranges))

    print(f"  ✓  Loaded {len(scans)} LiDAR scans")
    return scans, metadata


def scan_to_pointcloud(ranges, metadata):
    """Convert a 2D laser scan (polar) to an Open3D PointCloud (x, y, z=0)."""
    angle_min = metadata["angle_min"]
    angle_inc = metadata["angle_increment"]
    r_min = metadata["range_min"]
    r_max = metadata["range_max"]

    angles = angle_min + np.arange(len(ranges)) * angle_inc

    # Filter invalid ranges
    valid = (ranges >= r_min) & (ranges <= r_max) & np.isfinite(ranges)
    r = ranges[valid]
    a = angles[valid]

    # Polar → Cartesian in Camera Optical Frame (Z-forward, X-right, Y-down)
    # Original ROS: x_ros = r*cos(a), y_ros = r*sin(a)
    # Mapping to Camera: Z_cam = x_ros, X_cam = -y_ros, Y_cam = 0
    z = r * np.cos(a)
    x = -r * np.sin(a)
    y = np.zeros_like(x)

    points = np.column_stack([x, y, z])
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    return pcd


def match_scans_icp(source_pcd, target_pcd, max_distance, init_transform=None):
    """ICP registration between two 2D scan point clouds.

    Returns:
        success: bool
        transform: 4×4 relative transform
        information: 6×6 information matrix
        fitness: float (0-1)
    """
    if init_transform is None:
        init_transform = np.eye(4)

    result = o3d.pipelines.registration.registration_icp(
        source_pcd, target_pcd,
        max_distance,
        init_transform,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(),
        o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=50
        )
    )

    info = o3d.pipelines.registration.get_information_matrix_from_point_clouds(
        source_pcd, target_pcd, max_distance, result.transformation
    )

    return result.fitness > 0.1, result.transformation, info, result.fitness


def get_nearest_scan(scans, target_ts, max_diff=0.1):
    """Find the scan closest to target_ts within max_diff seconds."""
    best_idx = None
    best_diff = float("inf")
    for idx, (ts, _) in enumerate(scans):
        diff = abs(ts - target_ts)
        if diff < best_diff:
            best_diff = diff
            best_idx = idx
    if best_diff <= max_diff:
        return best_idx
    return None


# ---------------------------------------------------------------------------
# Pose graph
# ---------------------------------------------------------------------------

def build_pose_graph(pairs, intrinsic, cfg, odom_dict=None,
                     lidar_scans=None, lidar_meta=None, orb_trajectory=None,
                     dist_coeffs=None):
    """
    Build an optimal pose graph for GBP/LM solvers.
    Ensures ONLY ONE sequential edge exists between frames to prevent
    information overcounting, and regularizes information matrices.
    """
    slam_cfg = cfg["slam"]
    depth_scale = cfg["camera"]["depth_scale"]
    depth_trunc = slam_cfg["max_depth"]
    kf_interval = slam_cfg["keyframe_interval"]

    kf_indices = _select_keyframes_adaptive(
        pairs, odom_dict,
        min_dist=slam_cfg.get("keyframe_min_dist", 0.15),
        min_angle_deg=slam_cfg.get("keyframe_min_angle_deg", 15.0),
        max_interval=slam_cfg.get("keyframe_max_interval", kf_interval * 2),
    )
    n_kf = len(kf_indices)
    print(f"\n  Keyframes: {n_kf} (adaptive, from {len(pairs)} total frames)")

    print("  Loading keyframe images...")
    kf_rgbds = []
    kf_timestamps = []
    successful_kf_indices = []
    skipped = 0
    for ki in tqdm(kf_indices, desc="  Keyframes", unit="kf"):
        rgb_p, depth_p, ts = pairs[ki]
        try:
            rgbd = make_rgbd(rgb_p, depth_p, depth_scale, depth_trunc, convert_rgb_to_intensity=True)
            kf_rgbds.append(rgbd)
            kf_timestamps.append(ts)
            successful_kf_indices.append(ki)
        except Exception as e:
            skipped += 1

    if skipped:
        print(f"  ⚠  Skipped {skipped} corrupted keyframes")
        kf_indices = successful_kf_indices
        n_kf = len(kf_indices)

    pose_graph = o3d.pipelines.registration.PoseGraph()

    # Initialize first node at the robot's absolute world position from odom.
    # This ensures all robots start at their real world positions, so the joint
    # graph already has correct relative offsets between robots without needing
    # the spanning tree to compute them from scratch.
    T_ros_to_cam = np.array([
        [ 0, -1,  0,  0],
        [ 0,  0, -1,  0],
        [ 1,  0,  0,  0],
        [ 0,  0,  0,  1]
    ])
    T_cam_to_ros = np.linalg.inv(T_ros_to_cam)

    if orb_trajectory is not None:
        orb_times = list(orb_trajectory.keys())
        t_min, t_max = min(orb_times), max(orb_times)
        p0 = None
        if t_min <= kf_timestamps[0] <= t_max:
            p0 = get_nearest_pose(orb_trajectory, kf_timestamps[0])
        global_pose = p0 if p0 is not None else np.eye(4)
    elif odom_dict is not None:
        # Use the absolute odom position at the first keyframe
        odom_times_arr = np.array(sorted(odom_dict.keys()))
        idx0 = int(np.argmin(np.abs(odom_times_arr - kf_timestamps[0])))
        P_ros = odom_dict[odom_times_arr[idx0]]
        P_cam = T_ros_to_cam @ P_ros @ T_cam_to_ros
        global_pose = project_to_se2(P_cam)
    else:
        global_pose = np.eye(4)
    pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(global_pose))

    lidar_cfg = slam_cfg.get("lidar", {})
    use_lidar = lidar_cfg.get("enabled", False) and lidar_scans is not None
    icp_max_dist = lidar_cfg.get("icp_max_distance", 0.5)
    fitness_thresh = lidar_cfg.get("icp_fitness_threshold", 0.3)
    lidar_weight = lidar_cfg.get("weight", 1.0)
    
    # Sequential visual edges: skip when wheel odom is available — odom is more
    # reliable for translation on this dataset and hybrid odometry is slow.
    # Visual loop-closure verification is kept regardless, since it provides
    # long-range constraints that odom cannot.
    use_visual_seq = (cfg["slam"].get("odometry_method") not in ("wheel_odom", "hybrid")
                      and odom_dict is None)
    use_visual = use_visual_seq   # legacy alias used by LC section below

    print("\n  Computing multi-sensor joint factor graph edges...")

    # Cache ORB-SLAM2 time bounds once to avoid repeated list conversions
    if orb_trajectory is not None:
        orb_t_sorted = sorted(orb_trajectory.keys())
        orb_t_min, orb_t_max = orb_t_sorted[0], orb_t_sorted[-1]
    else:
        orb_t_min = orb_t_max = None

    # Precompute odom times array once for fast lookup in the node init loop
    if odom_dict is not None:
        _odom_times_arr = np.array(sorted(odom_dict.keys()))
    else:
        _odom_times_arr = None

    for i in tqdm(range(n_kf - 1), desc="  Edges", unit="edge"):
        init_trans = get_odom_prior(odom_dict, kf_timestamps[i], kf_timestamps[i + 1])
        odom_trans = project_to_se2(init_trans)
        dist = np.linalg.norm(odom_trans[:3, 3])

        # 1. Wheel-odom edge — always present; uncertainty grows with distance
        pose_graph.edges.append(
            o3d.pipelines.registration.PoseGraphEdge(
                i, i + 1, odom_trans, _odom_information(dist), uncertain=False
            )
        )

        # 2. Visual edge — independent constraint, added separately
        visual_trans = None
        if use_visual:
            if orb_trajectory is not None:
                p_src, p_tgt = None, None
                if orb_t_min <= kf_timestamps[i] <= orb_t_max:
                    p_src = get_nearest_pose(orb_trajectory, kf_timestamps[i])
                if orb_t_min <= kf_timestamps[i + 1] <= orb_t_max:
                    p_tgt = get_nearest_pose(orb_trajectory, kf_timestamps[i + 1])
                if p_src is not None and p_tgt is not None:
                    v_trans = project_to_se2(np.linalg.inv(p_src) @ p_tgt)
                    # ORB-SLAM2 poses are globally BA-optimised: trust rotation strongly,
                    # translation slightly less (scale was aligned to wheel odom, so they
                    # share a common scale but are not fully independent)
                    orb_info = np.eye(6)
                    orb_info[:3, :3] *= 2000.0  # translation
                    orb_info[3:, 3:] *= 8000.0  # rotation (BA-optimised, very accurate)
                    pose_graph.edges.append(
                        o3d.pipelines.registration.PoseGraphEdge(
                            i, i + 1, v_trans, orb_info, uncertain=False
                        )
                    )
                    visual_trans = v_trans
            else:
                success, v_trans, v_info = compute_pairwise_odometry(
                    kf_rgbds[i], kf_rgbds[i + 1], intrinsic, cfg,
                    init_transform=init_trans, dist_coeffs=dist_coeffs
                )
                if success:
                    v_trans_se2 = project_to_se2(v_trans)
                    pose_graph.edges.append(
                        o3d.pipelines.registration.PoseGraphEdge(
                            i, i + 1, v_trans_se2, v_info, uncertain=False
                        )
                    )
                    visual_trans = v_trans_se2

        # 3. LiDAR ICP edge — independent constraint, seeded by visual/odom
        if use_lidar:
            icp_init = visual_trans if visual_trans is not None else odom_trans
            idx_src = get_nearest_scan(lidar_scans, kf_timestamps[i])
            idx_tgt = get_nearest_scan(lidar_scans, kf_timestamps[i + 1])
            if idx_src is not None and idx_tgt is not None:
                src_pcd = scan_to_pointcloud(lidar_scans[idx_src][1], lidar_meta)
                tgt_pcd = scan_to_pointcloud(lidar_scans[idx_tgt][1], lidar_meta)
                if len(src_pcd.points) > 10 and len(tgt_pcd.points) > 10:
                    success, icp_trans, icp_info, fitness = match_scans_icp(
                        src_pcd, tgt_pcd, icp_max_dist, init_transform=icp_init
                    )
                    if success and fitness >= fitness_thresh:
                        icp_trans_se2 = project_to_se2(icp_trans)
                        icp_info = icp_info * lidar_weight
                        max_val = max(np.max(np.abs(icp_info)), 1e-9)
                        if max_val > 100.0:
                            icp_info = icp_info * (100.0 / max_val)
                        icp_info += np.eye(6) * 1e-3
                        pose_graph.edges.append(
                            o3d.pipelines.registration.PoseGraphEdge(
                                i, i + 1, icp_trans_se2, icp_info, uncertain=False
                            )
                        )

        # Node initialization: use absolute odom or ORB-SLAM2 pose when available.
        # Always use absolute position (not dead-reckoning) so the joint graph has
        # robots at their true world positions from the very start.
        if orb_trajectory is not None:
            p_next = None
            if orb_t_min <= kf_timestamps[i + 1] <= orb_t_max:
                p_next = get_nearest_pose(orb_trajectory, kf_timestamps[i + 1])
            global_pose = p_next if p_next is not None else global_pose @ odom_trans
        elif odom_dict is not None:
            idx_next = int(np.argmin(np.abs(_odom_times_arr - kf_timestamps[i + 1])))
            P_ros_next = odom_dict[_odom_times_arr[idx_next]]
            global_pose = project_to_se2(T_ros_to_cam @ P_ros_next @ T_cam_to_ros)
        else:
            global_pose = global_pose @ odom_trans
        pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(global_pose))

    # --- Loop closure edges ---
    lc_cfg = slam_cfg.get("loop_closure", {})
    if lc_cfg.get("intra_robot_enabled", True):
        min_hop_sep        = lc_cfg.get("intra_min_hop_separation", 0)
        use_visual_intra   = lc_cfg.get("intra_visual_lc", False)
        n_loops = 0

        if use_visual_intra:
            # CosPlace descriptor-based intra-robot LC.
            # Descriptor similarity replaces the (drift-corrupted) spatial pre-filter,
            # mirroring how inter-robot LC works and how ORB-SLAM2 finds loops.
            # ORB PnP is used for geometric verification with identity init so bad
            # wheel-odometry positions don't bias the transform estimate.
            import place_recognition as pr

            intra_top_k     = lc_cfg.get("intra_top_k", 50)
            intra_min_sim   = lc_cfg.get("intra_visual_min_similarity", 0.72)
            min_orb_inliers = lc_cfg.get("visual_min_orb_inliers", 8)

            print(f"\n  Detecting intra-robot loop closures "
                  f"(CosPlace, sim≥{intra_min_sim}, min_hop={min_hop_sep})...")
            encoder = pr.PlaceEncoder(device="cpu")
            descs = encoder.encode_keyframes(pairs, kf_indices)
            print(f"  Encoded {descs.shape[0]} keyframe descriptors")

            if descs.shape[0] > 1:
                raw_candidates = pr.find_place_matches(
                    descs, descs,
                    top_k=intra_top_k * 5,
                    min_similarity=intra_min_sim,
                    min_separation=5,
                )
                candidates = [
                    (ci, cj, s) for ci, cj, s in raw_candidates
                    if ci > cj and (min_hop_sep == 0 or (ci - cj) >= min_hop_sep)
                ]
                print(f"  {len(candidates)} candidates after hop filter → ORB verifying...")

                for kf_i, kf_j, _sim in candidates:
                    if n_loops >= intra_top_k:
                        break
                    rgb_i, d_i, _ = pairs[kf_indices[kf_i]]
                    rgb_j, d_j, _ = pairs[kf_indices[kf_j]]
                    try:
                        rgbd_i = make_rgbd(rgb_i, d_i, depth_scale, depth_trunc,
                                           convert_rgb_to_intensity=True)
                        rgbd_j = make_rgbd(rgb_j, d_j, depth_scale, depth_trunc,
                                           convert_rgb_to_intensity=True)
                    except Exception:
                        continue
                    orb_ok, orb_trans, orb_info, orb_inliers = compute_pairwise_odometry_orb(
                        rgbd_i, rgbd_j, intrinsic, cfg,
                        init_transform=np.eye(4), dist_coeffs=dist_coeffs
                    )
                    if not orb_ok or orb_inliers < min_orb_inliers:
                        continue
                    lc_trans = project_to_se2(orb_trans)
                    lc_info  = orb_info * 0.05 + np.eye(6) * 1e-3
                    pose_graph.edges.append(
                        o3d.pipelines.registration.PoseGraphEdge(
                            kf_i, kf_j, lc_trans, lc_info, uncertain=True
                        )
                    )
                    n_loops += 1

            print(f"  ✓  Found {n_loops} loop closures (CosPlace+ORB)")

        else:
            # Spatial-filter-based intra-robot LC (original approach).
            # Works when odometry is accurate; degrades in drift-heavy or
            # repetitive environments.
            search_interval = lc_cfg.get("search_interval", 30)
            dist_thresh     = lc_cfg.get("distance_threshold", 0.15)
            print(f"\n  Detecting loop closures "
                  f"(spatial, interval={search_interval}, min_hop={min_hop_sep})...")

            for i in tqdm(range(0, n_kf, search_interval), desc="  Loop closure", unit="check"):
                for j in range(0, i - search_interval, search_interval):
                    if min_hop_sep > 0 and (i - j) < min_hop_sep:
                        continue
                    pose_i = pose_graph.nodes[i].pose
                    pose_j = pose_graph.nodes[j].pose
                    init_trans = np.linalg.inv(pose_i) @ pose_j

                    t_norm = np.linalg.norm(init_trans[:3, 3])
                    if t_norm > 3.0:
                        continue

                    edge_accepted = False
                    lc_trans = np.eye(4)
                    lc_info  = np.eye(6)

                    if use_lidar:
                        idx_src = get_nearest_scan(lidar_scans, kf_timestamps[i])
                        idx_tgt = get_nearest_scan(lidar_scans, kf_timestamps[j])
                        if idx_src is not None and idx_tgt is not None:
                            src_pcd = scan_to_pointcloud(lidar_scans[idx_src][1], lidar_meta)
                            tgt_pcd = scan_to_pointcloud(lidar_scans[idx_tgt][1], lidar_meta)
                            icp_succ, icp_trans, icp_info, icp_fit = match_scans_icp(
                                src_pcd, tgt_pcd, icp_max_dist, init_transform=init_trans
                            )
                            if icp_succ and icp_fit >= dist_thresh:
                                lc_trans = icp_trans
                                lc_info  = (icp_info * lidar_weight * 0.5) + np.eye(6) * 1e-3
                                edge_accepted = True

                    if not edge_accepted:
                        success, v_trans, v_info = compute_pairwise_odometry(
                            kf_rgbds[i], kf_rgbds[j], intrinsic, cfg,
                            init_transform=init_trans, dist_coeffs=dist_coeffs
                        )
                        if success:
                            delta = v_trans @ np.linalg.inv(init_trans)
                            if np.linalg.norm(delta[:3, 3]) < 0.3:
                                lc_trans = v_trans
                                lc_info  = v_info * 0.05 + np.eye(6) * 1e-3
                                edge_accepted = True

                    if edge_accepted:
                        delta = lc_trans @ np.linalg.inv(init_trans)
                        if np.linalg.norm(delta[:3, 3]) < 1.0:
                            lc_trans = project_to_se2(lc_trans)
                            pose_graph.edges.append(
                                o3d.pipelines.registration.PoseGraphEdge(
                                    i, j, lc_trans, lc_info, uncertain=True
                                )
                            )
                            n_loops += 1

            print(f"  ✓  Found {n_loops} loop closures")

    return pose_graph, kf_indices, kf_timestamps


def detect_inter_robot_visual_lc(joint_pose_graph, all_pairs, all_kf_indices,
                                  all_intrinsics, all_dist_coeffs, cfg):
    """Find inter-robot loop closures via CosPlace descriptors + ICP verification.

    Uses a ResNet18/GeM place-recognition model to rank cross-robot keyframe
    pairs by visual similarity, then verifies only the top-K candidates with
    RGB-D ICP.  This replaces the naive distance-based pre-filter that produced
    hundreds of candidates per pair and caused chi2 explosion in GBP.
    """
    import place_recognition as pr

    lc_cfg            = cfg["slam"].get("loop_closure", {})
    delta_thresh      = lc_cfg.get("inter_robot_delta_thresh", 2.0)
    depth_scale       = cfg["camera"]["depth_scale"]
    depth_trunc       = cfg["slam"]["max_depth"]
    top_k             = lc_cfg.get("inter_robot_max_constraints", 15)
    candidate_mul     = lc_cfg.get("visual_candidate_multiplier", 3)
    min_similarity    = lc_cfg.get("visual_min_similarity", 0.70)
    min_separation    = lc_cfg.get("visual_min_separation", 5)
    spatial_thresh    = lc_cfg.get("inter_robot_distance_threshold", 5.0)
    min_orb_inliers   = lc_cfg.get("visual_min_orb_inliers", 12)

    encoder = pr.PlaceEncoder(device="cpu")
    n_robots = len(all_pairs)
    new_edges = []

    # Encode all keyframes once per robot (cached per robot index)
    print("  [Visual LC] Encoding keyframe descriptors with CosPlace...")
    all_descs = []
    for r in range(n_robots):
        descs = encoder.encode_keyframes(all_pairs[r], all_kf_indices[r])
        all_descs.append(descs)
        print(f"    Robot {r}: {descs.shape[0]} keyframes encoded")

    for r1 in range(n_robots):
        for r2 in range(r1 + 1, n_robots):
            off1 = sum(len(all_kf_indices[k]) for k in range(r1))
            off2 = sum(len(all_kf_indices[k]) for k in range(r2))
            kf1, kf2 = all_kf_indices[r1], all_kf_indices[r2]
            intrinsic   = all_intrinsics[r1]
            dist_coeffs = all_dist_coeffs[r1]

            # CosPlace similarity ranking — returns (i, j, sim) sorted best-first
            matches = pr.find_place_matches(
                all_descs[r1], all_descs[r2],
                top_k=top_k * candidate_mul,
                min_similarity=min_similarity,
                min_separation=min_separation,
            )

            if not matches:
                print(f"  Visual LC [{r1}↔{r2}]: no descriptor matches above threshold")
                continue

            print(f"  Visual LC [{r1}↔{r2}]: {len(matches)} descriptor candidates → ICP verifying...")
            n_verified = 0

            for i, j, sim in matches:
                if n_verified >= top_k:
                    break

                pose_i = joint_pose_graph.nodes[off1 + i].pose
                pose_j = joint_pose_graph.nodes[off2 + j].pose
                init_t = np.linalg.inv(pose_i) @ pose_j

                # Spatial sanity check: descriptor match should still be nearby
                if np.linalg.norm(init_t[:3, 3]) > spatial_thresh:
                    continue

                rgb1, d1, _ = all_pairs[r1][kf1[i]]
                rgb2, d2, _ = all_pairs[r2][kf2[j]]
                try:
                    rgbd1 = make_rgbd(rgb1, d1, depth_scale, depth_trunc, convert_rgb_to_intensity=True)
                    rgbd2 = make_rgbd(rgb2, d2, depth_scale, depth_trunc, convert_rgb_to_intensity=True)
                except Exception:
                    continue

                success, v_trans, v_info = compute_pairwise_odometry(
                    rgbd1, rgbd2, intrinsic, cfg,
                    init_transform=init_t, dist_coeffs=dist_coeffs
                )
                if not success:
                    continue
                if not np.all(np.isfinite(v_trans)):
                    continue
                if np.linalg.norm((v_trans @ np.linalg.inv(init_t))[:3, 3]) > delta_thresh:
                    continue

                try:
                    orb_ok, orb_trans, orb_info, orb_inliers = compute_pairwise_odometry_orb(
                        rgbd1, rgbd2, intrinsic, cfg, init_transform=init_t, dist_coeffs=dist_coeffs
                    )
                except Exception:
                    orb_ok = False
                    orb_inliers = 0

                if not orb_ok or orb_inliers < min_orb_inliers:
                    continue

                lc_trans = project_to_se2(v_trans)
                lc_info = np.diag([8., 0., 8., 0., 0., 0.])
                new_edges.append((off1 + i, off2 + j, lc_trans, lc_info))
                n_verified += 1

            print(f"  Visual LC [{r1}↔{r2}]: {n_verified} verified  (sim≥0.70, ICP+delta filter)")

    return new_edges


def optimise_pose_graph(pose_graph, cfg, joint=False, extra_anchors=None):
    """Modular global pose graph optimisation."""

    opt_type = cfg["slam"].get("optimizer", "lm").lower()

    if opt_type == "admm":
        print("\n  Optimising pose graph (Distributed Consensus ADMM)...")
        from admm_optimizer import optimise_pose_graph_admm
        pose_graph = optimise_pose_graph_admm(pose_graph, num_iterations=15, rho=1.0)
        print("  ✓  Pose graph optimised via ADMM")

    elif opt_type == "gbp":
        print("\n  Optimising pose graph (Gaussian Belief Propagation)...")
        from gbp_optimizer import optimise_pose_graph_gbp
        if joint:
            gbp_iters = cfg["slam"].get("gbp_joint_iterations",
                                        cfg["slam"].get("gbp_iterations", 150))
        else:
            gbp_iters = cfg["slam"].get("gbp_iterations", 30)
        gbp_damping = cfg["slam"].get("gbp_damping", 0.3)
        pose_graph = optimise_pose_graph_gbp(pose_graph, num_iterations=gbp_iters,
                                             damping=gbp_damping, extra_anchors=extra_anchors)
        print("  ✓  Pose graph optimised via GBP")
        
    else:
        # Default Open3D Levenberg-Marquardt (Centralized)
        print("\n  Optimising pose graph (Open3D Levenberg-Marquardt)...")
        option = o3d.pipelines.registration.GlobalOptimizationOption(
            max_correspondence_distance=0.05,
            edge_prune_threshold=0.25,
            preference_loop_closure=2.0,
            reference_node=0,
        )
        o3d.pipelines.registration.global_optimization(
            pose_graph,
            o3d.pipelines.registration.GlobalOptimizationLevenbergMarquardt(),
            o3d.pipelines.registration.GlobalOptimizationConvergenceCriteria(),
            option,
        )
        print("  ✓  Pose graph optimised via LM")

    return pose_graph


# ---------------------------------------------------------------------------
# TSDF integration
# ---------------------------------------------------------------------------

def integrate_tsdf(pairs, kf_indices, pose_graph, intrinsic, cfg):
    """Integrate keyframe RGB-D images into a TSDF volume."""
    slam_cfg = cfg["slam"]
    depth_scale = cfg["camera"]["depth_scale"]
    voxel_size = slam_cfg["voxel_size"]
    sdf_trunc = slam_cfg["sdf_trunc"]
    depth_trunc = slam_cfg["max_depth"]

    print(f"\n  TSDF integration (voxel={voxel_size}m, trunc={sdf_trunc}m)...")

    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel_size,
        sdf_trunc=sdf_trunc,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
    )

    for node_idx, ki in enumerate(tqdm(kf_indices, desc="  Integrating", unit="kf")):
        if node_idx >= len(pose_graph.nodes):
            break
        rgb_p, depth_p, _ = pairs[ki]
        rgbd = make_rgbd(rgb_p, depth_p, depth_scale, depth_trunc, convert_rgb_to_intensity=False)
        pose = pose_graph.nodes[node_idx].pose
        T_cam_correction = np.eye(4)
        T_cam_correction[0, 0] = -1
        T_cam_correction[1, 1] = -1
        
        extrinsic = T_cam_correction @ np.linalg.inv(pose)
        volume.integrate(rgbd, intrinsic, extrinsic)

    print("  Extracting mesh and point cloud...")
    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    pcd = volume.extract_point_cloud()

    print(f"  ✓  Mesh: {len(mesh.vertices)} vertices, "
          f"{len(mesh.triangles)} triangles")
    print(f"  ✓  Point cloud: {len(pcd.points)} points")

    return mesh, pcd


# ---------------------------------------------------------------------------
# Save results
# ---------------------------------------------------------------------------

def save_trajectory(pose_graph, kf_timestamps, output_path):
    """Save estimated trajectory in TUM format."""
    from scipy.spatial.transform import Rotation

    lines = []
    for i, ts in enumerate(kf_timestamps):
        if i >= len(pose_graph.nodes):
            break
        pose = pose_graph.nodes[i].pose
        t = pose[:3, 3]
        q = Rotation.from_matrix(pose[:3, :3]).as_quat()  # [qx,qy,qz,qw]
        lines.append(
            f"{ts:.6f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} "
            f"{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"
        )

    with open(output_path, "w") as f:
        f.write("# timestamp tx ty tz qx qy qz qw\n")
        f.write("\n".join(lines) + "\n")

    print(f"  ✓  Trajectory ({len(lines)} poses) → {output_path}")


def plot_and_save_trajectories(pose_graph, all_kf_timestamps, output_path, data_dirs=None):
    """Plot estimated trajectories in 2D (X vs Z) using Matplotlib and save the plot."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.figure(figsize=(10, 8))

    colors = ['r', 'b', 'g', 'y', 'm', 'c']
    node_offset = 0

    # Collect SLAM XZ positions per robot for GT alignment
    slam_xz_all = []

    for robot_idx, kf_ts in enumerate(all_kf_timestamps):
        count = len(kf_ts)
        xs, zs = [], []
        for i in range(node_offset, node_offset + count):
            if i >= len(pose_graph.nodes):
                break
            pose = pose_graph.nodes[i].pose
            xs.append(pose[0, 3])
            zs.append(pose[2, 3])

        if len(xs) > 0:
            plt.plot(xs, zs, label=f"Robot {robot_idx}", color=colors[robot_idx % len(colors)], linewidth=2)
            plt.scatter(xs[0], zs[0], color='black', marker='o', s=50, zorder=5)
            plt.scatter(xs[-1], zs[-1], color='red', marker='x', s=50, zorder=5)

        slam_xz_all.append((np.array(kf_ts), np.column_stack([xs, zs]) if xs else np.empty((0, 2))))
        node_offset += count

    # BENCHMARK EDIT C: the upstream MoCap (mocap.txt) overlay was removed — the algorithm never reads ground truth;
    # evaluation against MoCap happens only in publication/pipeline/evaluate.py.

    plt.title("Multi-Robot Localised Trajectories (2D Projection)")
    plt.xlabel("X Position (meters)")
    plt.ylabel("Z Position (meters)")
    plt.legend(fontsize=8)
    plt.grid(True)
    plt.axis('equal')

    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    plt.close()
    print(f"  ✓  Trajectory plot → {output_path}")


def save_results(mesh, pcd, pose_graph, kf_timestamps, output_dir):
    """Save all outputs."""
    os.makedirs(output_dir, exist_ok=True)

    # Trajectory
    save_trajectory(
        pose_graph, kf_timestamps,
        os.path.join(output_dir, "estimated_trajectory.txt")
    )

    # 3D models
    mesh_path = os.path.join(output_dir, "reconstruction.ply")
    pcd_path = os.path.join(output_dir, "pointcloud.ply")
    o3d.io.write_triangle_mesh(mesh_path, mesh)
    o3d.io.write_point_cloud(pcd_path, pcd)
    print(f"  ✓  Mesh          → {mesh_path}")
    print(f"  ✓  Point cloud   → {pcd_path}")


# ---------------------------------------------------------------------------
# 2D Occupancy grid
# ---------------------------------------------------------------------------

def generate_occupancy_grid(all_lidar_scans, all_lidar_meta, pose_graph,
                            all_kf_timestamps, cfg, output_dir):
    """Generate a joint 2D occupancy grid map from all LiDAR scans using optimised poses."""
    grid_cfg = cfg["slam"].get("occupancy_grid", {})
    if not grid_cfg.get("enabled", False):
        return
        
    # Find the first valid meta to use for dimensions
    valid_meta = next((m for m in all_lidar_meta if m is not None), None)
    if not valid_meta:
        print("  ⚠  No LiDAR data — skipping occupancy grid.")
        return

    resolution = grid_cfg.get("resolution", 0.05)  # m/pixel
    map_size = grid_cfg.get("map_size", 30.0)       # metres
    occ_thresh = grid_cfg.get("occupied_threshold", 0.7)
    free_thresh = grid_cfg.get("free_threshold", 0.3)

    grid_dim = int(map_size / resolution)
    origin = grid_dim // 2  # robot starts at centre

    # Log-odds grid (0 = unknown)
    log_odds = np.zeros((grid_dim, grid_dim), dtype=np.float32)
    l_occ = np.log(0.9 / 0.1)   # log-odds for occupied
    l_free = np.log(0.3 / 0.7)  # log-odds for free

    print(f"\n  Generating Joint 2D occupancy grid ({grid_dim}×{grid_dim}, "
          f"res={resolution}m)...")

    n_integrated = 0
    node_offset = 0

    for robot_idx in range(len(all_lidar_scans)):
        lidar_scans = all_lidar_scans[robot_idx]
        lidar_meta = all_lidar_meta[robot_idx]
        kf_timestamps = all_kf_timestamps[robot_idx]
        
        if not lidar_scans or not lidar_meta:
            node_offset += len(kf_timestamps)
            continue
            
        angle_min = lidar_meta["angle_min"]
        angle_inc = lidar_meta["angle_increment"]
        r_min = lidar_meta["range_min"]
        r_max = lidar_meta["range_max"]

        for local_idx, ts in enumerate(kf_timestamps):
            global_node_idx = node_offset + local_idx
            if global_node_idx >= len(pose_graph.nodes):
                break

            scan_idx = get_nearest_scan(lidar_scans, ts)
            if scan_idx is None:
                continue

            _, ranges = lidar_scans[scan_idx]
            pose = pose_graph.nodes[global_node_idx].pose

            # Robot position in grid coords
            rx = pose[0, 3] / resolution + origin
            ry = pose[2, 3] / resolution + origin
            yaw = np.arctan2(pose[0, 2], pose[0, 0])

            angles = angle_min + np.arange(len(ranges)) * angle_inc

            for j in range(len(ranges)):
                r = ranges[j]
                if not np.isfinite(r) or r < r_min or r > r_max:
                    continue

                # In camera optical frame (grid_x=X_cam, grid_y=Z_cam), a beam at
                # lidar angle α (0=forward=+Z_cam) for robot heading θ projects as
                # (sin(θ−α), cos(θ−α)) in (grid_x, grid_y).
                beam_angle = yaw - angles[j]
                ex = rx + (r / resolution) * np.sin(beam_angle)
                ey = ry + (r / resolution) * np.cos(beam_angle)

                x0, y0 = int(round(rx)), int(round(ry))
                x1, y1 = int(round(ex)), int(round(ey))
                for bx, by in _bresenham(x0, y0, x1, y1):
                    if 0 <= bx < grid_dim and 0 <= by < grid_dim:
                        log_odds[by, bx] += l_free

                if 0 <= x1 < grid_dim and 0 <= y1 < grid_dim:
                    log_odds[y1, x1] += l_occ

            n_integrated += 1
            
        node_offset += len(kf_timestamps)

    # Clamp log-odds
    log_odds = np.clip(log_odds, -10, 10)

    # Convert to probability
    prob = 1.0 - 1.0 / (1.0 + np.exp(log_odds))

    # Create grayscale image: 0=occupied (black), 255=free (white), 128=unknown
    grid_img = np.full((grid_dim, grid_dim), 128, dtype=np.uint8)
    grid_img[prob > occ_thresh] = 0     # occupied
    grid_img[prob < free_thresh] = 255  # free

    os.makedirs(output_dir, exist_ok=True)
    map_path = os.path.join(output_dir, "joint_occupancy_grid.png")
    cv2.imwrite(map_path, grid_img)

    # Save map metadata (for navigation use)
    map_meta = {
        "resolution": resolution,
        "origin_x": -map_size / 2,
        "origin_y": -map_size / 2,
        "width": grid_dim,
        "height": grid_dim,
        "occupied_threshold": occ_thresh,
        "free_threshold": free_thresh,
        "scans_integrated": n_integrated,
    }
    with open(os.path.join(output_dir, "joint_occupancy_grid_meta.json"), "w") as f:
        json.dump(map_meta, f, indent=2)

    print(f"  ✓  Joint occupancy grid ({n_integrated} scans) → {map_path}")
    return grid_img


def _bresenham(x0, y0, x1, y1):
    """Bresenham's line algorithm — yields (x, y) cells along the ray."""
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy

    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy

    return cells


# ---------------------------------------------------------------------------
# Visualisation
# ---------------------------------------------------------------------------

def visualise_results(mesh, pcd, pose_graph, node_counts=None):
    """Interactive 3D viewer for the reconstruction."""
    print("\n  Launching 3D viewer (close window to continue)...")

    geometries = []
    if pcd is not None and not pcd.is_empty():
        geometries.append(pcd)
    if mesh is not None and not mesh.is_empty():
        geometries.append(mesh)
    
    if node_counts is not None:
        # Paint each robot's trajectory in a distinct color and prevent webbing
        colors = [
            [1.0, 0.1, 0.1],  # Robot 0: Bright Red
            [0.1, 0.6, 1.0],  # Robot 1: Sleek Blue
            [0.1, 0.9, 0.4],  # Robot 2: Neon Green
            [1.0, 0.7, 0.0],  # Robot 3: Bright Orange/Gold
            [0.8, 0.2, 1.0],  # Robot 4: Violet
        ]
        
        node_offset = 0
        for robot_idx, count in enumerate(node_counts):
            traj_points = []
            for node_idx in range(node_offset, node_offset + count):
                traj_points.append(pose_graph.nodes[node_idx].pose[:3, 3])
            
            if len(traj_points) > 1:
                traj_lines = [[i, i + 1] for i in range(len(traj_points) - 1)]
                line_set = o3d.geometry.LineSet(
                    points=o3d.utility.Vector3dVector(traj_points),
                    lines=o3d.utility.Vector2iVector(traj_lines),
                )
                # Select color cyclically
                color = colors[robot_idx % len(colors)]
                line_set.paint_uniform_color(color)
                geometries.append(line_set)
                
            node_offset += count
    else:
        # Fallback to single red trajectory
        traj_points = []
        for node in pose_graph.nodes:
            traj_points.append(node.pose[:3, 3])

        if len(traj_points) > 1:
            traj_lines = [[i, i + 1] for i in range(len(traj_points) - 1)]
            line_set = o3d.geometry.LineSet(
                points=o3d.utility.Vector3dVector(traj_points),
                lines=o3d.utility.Vector2iVector(traj_lines),
            )
            line_set.paint_uniform_color([1, 0, 0])
            geometries.append(line_set)

    o3d.visualization.draw_geometries(
        geometries,
        window_name="SLAM Reconstruction",
        width=1280, height=720,
    )



# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="RGB-D SLAM Pipeline")
    parser.add_argument("--data", type=str, nargs="+", help="One or more extracted data directories")
    parser.add_argument("--config", type=str, default="config/config.yaml")
    parser.add_argument("--output", type=str, default="slam_output")
    parser.add_argument("--no-vis", action="store_true", help="Skip visualisation")
    parser.add_argument("--localization-only", action="store_true", default=True, help="Only run localization, skip TSDF reconstruction and occupancy grid mapping (default: True)")
    parser.add_argument("--mapping", action="store_false", dest="localization_only", help="Enable TSDF dense mapping and occupancy grid mapping")
    args = parser.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)

    data_dirs = args.data or [cfg["extraction"]["output_dir"]]
    
    print(f"\n{'='*60}")
    print(f"  Multi-Robot RGB-D + LiDAR SLAM Pipeline")
    print(f"{'='*60}")
    print(f"  Robots : {len(data_dirs)}")
    for d in data_dirs: print(f"    - {d}")
    print(f"{'='*60}\n")

    t0 = time.time()
    
    joint_pose_graph = o3d.pipelines.registration.PoseGraph()
    all_kf_indices = []
    all_kf_timestamps = []
    all_pairs = []
    all_lidar_scans = []
    all_lidar_meta = []
    all_intrinsics = []
    all_dist_coeffs = []
    
    robot_offset = 0

    # 1-3. Build local pose graphs for each robot
    for robot_idx, data_dir in enumerate(data_dirs):
        print(f"\n[Robot {robot_idx}] Loading and building local graph: {data_dir}")
        intrinsic = load_intrinsics(data_dir, cfg)
        pairs = load_associations(data_dir)
        
        odom_dict = None
        if cfg["slam"].get("use_wheel_odom_prior", False):
            odom_dict = load_wheel_odom(data_dir)

        lidar_scans, lidar_meta = [], None
        if cfg["slam"].get("lidar", {}).get("enabled", False):
            lidar_scans, lidar_meta = load_lidar_scans(data_dir)
            
        all_lidar_scans.append(lidar_scans)
        all_lidar_meta.append(lidar_meta)

        # Check if we should use ORB-SLAM trajectory
        orb_trajectory = None
        method_name = cfg["slam"].get("odometry_method", "hybrid").replace("-", "_")
        if method_name == "orb_slam":
            # The only genuine raw monocular ORB-SLAM trajectory is stored in:
            # slam_output/<dataset_directory_name>/orb_slam_results.txt
            dir_name = os.path.basename(os.path.normpath(data_dir))
            
            # Check global slam_output cache and local directories for pre-computed results
            precomputed_path = os.path.join("slam_output", dir_name, "orb_slam_results.txt")
            local_path = os.path.join(args.output, dir_name, "orb_slam_results.txt")
            
            if os.path.isfile(precomputed_path):
                trajectory_path = precomputed_path
            elif os.path.isfile(local_path):
                trajectory_path = local_path
            else:
                trajectory_path = precomputed_path
                print(f"\n  ⚠  ORB-SLAM trajectory not found for Robot {robot_idx} in precomputed locations.")
                print(f"  🚀 Running ORB-SLAM2 automatically to generate the trajectory at: {trajectory_path}")
                os.makedirs(os.path.dirname(trajectory_path), exist_ok=True)
                
                cmd = ["./run_orbslam.sh", "run", "robot_camera.yaml", data_dir, trajectory_path]
                print(f"  Executing command: {' '.join(cmd)}")
                import subprocess
                try:
                    subprocess.run(cmd, check=True)
                    print(f"  ✓  ORB-SLAM2 completed successfully for Robot {robot_idx}!")
                except subprocess.CalledProcessError as e:
                    print(f"  ❌  ORB-SLAM2 execution failed: {e}")
            
            if os.path.isfile(trajectory_path):
                print(f"  -> Loading ORB-SLAM trajectory from {trajectory_path}...")
                orb_trajectory = load_orb_trajectory(trajectory_path)
                
                # Perform automatic metric scaling alignment
                if odom_dict is not None:
                    # We need the keyframe timestamps that will be processed
                    kf_interval = cfg["slam"]["keyframe_interval"]
                    kf_indices = list(range(0, len(pairs), kf_interval))
                    kf_ts = [pairs[ki][2] for ki in kf_indices if ki < len(pairs)]
                    orb_trajectory = scale_orb_trajectory(orb_trajectory, odom_dict, kf_ts)
            else:
                print(f"  ⚠  Unable to load ORB-SLAM trajectory for Robot {robot_idx}")

        dist_coeffs = load_dist_coeffs(data_dir)

        # Build local graph
        local_graph, kf_indices, kf_ts = build_pose_graph(
            pairs, intrinsic, cfg, odom_dict,
            lidar_scans=lidar_scans, lidar_meta=lidar_meta,
            orb_trajectory=orb_trajectory,
            dist_coeffs=dist_coeffs
        )

        # Phase-1 pre-optimisation: correct per-robot drift before inter-robot
        # alignment. Cube of Chaos sees metres of dead-reckoning error on raw
        # odometry poses, causing yaw resolution to fail. Optimising each robot's
        # local graph first (odometry + intra-robot loop closures only) reduces
        # drift to centimetres so CoC can reliably disambiguate yaw.
        print(f"  Pre-optimising Robot {robot_idx} local graph...")
        local_graph = optimise_pose_graph(local_graph, cfg)

        # Merge into joint graph
        # Offset the node indices for the edges
        for edge in local_graph.edges:
            edge.source_node_id += robot_offset
            edge.target_node_id += robot_offset
            joint_pose_graph.edges.append(edge)
            
        for node in local_graph.nodes:
            joint_pose_graph.nodes.append(node)
            
        all_kf_indices.append(kf_indices)
        all_kf_timestamps.append(kf_ts)
        all_pairs.append(pairs)
        all_intrinsics.append(intrinsic)
        all_dist_coeffs.append(dist_coeffs if dist_coeffs is not None else np.zeros(5))
        
        robot_offset += len(local_graph.nodes)

    # 4. Add Inter-Robot Loop Closures (Communication via AprilTags)
    print("\n[4] Linking multi-robot trajectories via AprilTags...")
    n_inter_loops = 0
    _rba_tag_edges = []   # tag-only edges for RBA (excludes visual LC)
    
    # Official registered tags — loaded from config so different scenarios don't need code changes
    tag_to_robot = {int(k): int(v) for k, v in cfg.get("slam", {}).get("tag_to_robot", {4: 0, 1: 1, 7: 2, 5: 3}).items()}
    
    from scipy.spatial.transform import Rotation
    
    # Pass 1: Parse all edges
    parsed_tag_edges = []
    
    for r1, data_dir in enumerate(data_dirs if cfg.get("slam", {}).get("loop_closure", {}).get("enabled", True) else []):
        tags_file = os.path.join(data_dir, "tags.txt")
        if not os.path.exists(tags_file):
            continue
            
        offset1 = sum(len(all_kf_indices[k]) for k in range(r1))
        kf_timestamps_1 = np.array(all_kf_timestamps[r1])
        
        with open(tags_file, 'r') as f:
            for line in f:
                if line.startswith("#") or not line.strip(): continue
                parts = line.split()
                if len(parts) < 9: continue
                
                ts = float(parts[0])
                tag_id = int(parts[1])
                
                if tag_id not in tag_to_robot: continue
                r2 = tag_to_robot[tag_id]
                if r1 == r2 or r1 >= len(all_kf_indices) or r2 >= len(all_kf_indices): continue
                
                tx, ty, tz = float(parts[2]), float(parts[3]), float(parts[4])
                qx, qy, qz, qw = float(parts[5]), float(parts[6]), float(parts[7]), float(parts[8])
                
                T_apriltag = np.eye(4)
                T_apriltag[:3, :3] = Rotation.from_quat([qx, qy, qz, qw]).as_matrix()
                T_apriltag[:3, 3] = [tx, ty, tz]
                
                T_opt_to_base = np.array([
                    [ 0,  0,  1,  0],
                    [-1,  0,  0,  0],
                    [ 0, -1,  0,  0],
                    [ 0,  0,  0,  1]
                ])
                
                tag_in_base = T_opt_to_base @ T_apriltag
                
                idx1 = np.argmin(np.abs(kf_timestamps_1 - ts))
                node_i = offset1 + idx1
                
                offset2 = sum(len(all_kf_indices[k]) for k in range(r2))
                kf_timestamps_2 = np.array(all_kf_timestamps[r2])
                idx2 = np.argmin(np.abs(kf_timestamps_2 - ts))
                
                if abs(kf_timestamps_1[idx1] - ts) > 0.5 or abs(kf_timestamps_2[idx2] - ts) > 0.5:
                    continue
                    
                node_j = offset2 + idx2
                
                parsed_tag_edges.append({
                    'r1': r1, 'r2': r2, 'ts': ts,
                    'node_i': node_i, 'node_j': node_j,
                    'tag_in_base': tag_in_base,
                    'pose_i': joint_pose_graph.nodes[node_i].pose,
                    'pose_j': joint_pose_graph.nodes[node_j].pose,
                    'offset2': offset2, 'offset1': offset1
                })

    # Pre-compute orbital radii from odom for Procrustes distance filtering.
    # Needed here because Pass 2.6 computes them too late to protect Pass 2.
    _T_ros_to_cam_p2 = np.array([[ 0,-1, 0, 0],[ 0, 0,-1, 0],[ 1, 0, 0, 0],[ 0, 0, 0, 1]], dtype=float)
    _T_cam_to_ros_p2 = np.linalg.inv(_T_ros_to_cam_p2)
    _proc_orbital_radii = []
    from scipy.spatial.transform import Rotation as _RotP2
    for _rd2 in range(len(data_dirs)):
        _op2 = os.path.join(data_dirs[_rd2], "odom.txt")
        _xe, _ze = [], []
        if os.path.isfile(_op2):
            with open(_op2) as _fo2:
                for _lo2 in _fo2:
                    if _lo2.startswith('#') or not _lo2.strip(): continue
                    _pp2 = _lo2.split()
                    if len(_pp2) < 8: continue
                    _Tr2 = np.eye(4)
                    _Tr2[:3,:3] = _RotP2.from_quat([float(_pp2[4]),float(_pp2[5]),float(_pp2[6]),float(_pp2[7])]).as_matrix()
                    _Tr2[:3,3]  = [float(_pp2[1]),float(_pp2[2]),float(_pp2[3])]
                    _Tc2 = _T_ros_to_cam_p2 @ _Tr2 @ _T_cam_to_ros_p2
                    _xe.append(_Tc2[0,3]); _ze.append(_Tc2[2,3])
        if _xe:
            _arr2 = np.array(list(zip(_xe, _ze)))
            _c2 = _arr2.mean(0)
            _proc_orbital_radii.append(float(np.mean(np.linalg.norm(_arr2 - _c2, axis=1))))
        else:
            _proc_orbital_radii.append(1.0)
    print("    [Pass 2 pre] Orbital radii for Procrustes filter: " +
          ", ".join(f"R{_r}={_proc_orbital_radii[_r]:.3f}m" for _r in range(len(data_dirs))))

    # Pass 2: Spanning Tree & 4-Hypothesis Yaw Resolution
    import resolve_yaw
    shifted_robots = {0}  # Robot 0 is Procrustes anchor
    resolved_yaw_offsets = {}   # (r1,r2) → resolved CoC yaw offset (radians)
    coc_succeeded_pairs = set() # pairs where yaw disambiguation succeeded
    
    # Sort by tag distance (closest first) so the spanning tree uses the most
    # accurate detection available for each robot-pair frame alignment.
    parsed_tag_edges.sort(key=lambda x: np.linalg.norm(x['tag_in_base'][:3, 3]))
    
    # Build Spanning Tree via proper Connected Components logic
    while len(shifted_robots) < len(data_dirs) and cfg.get("slam", {}).get("loop_closure", {}).get("enabled", True):
        found_edge = False
        for edge in parsed_tag_edges:
            r1, r2 = edge['r1'], edge['r2']
            if (r2 not in shifted_robots and r1 in shifted_robots) or (r1 not in shifted_robots and r2 in shifted_robots):
                
                node_i, node_j = edge['node_i'], edge['node_j']
                tag_in_base = edge['tag_in_base']
                pose_i = joint_pose_graph.nodes[node_i].pose
                pose_j = joint_pose_graph.nodes[node_j].pose
                
                r1_is_anchor = (r1 in shifted_robots)
                anchor_r = r1 if r1_is_anchor else r2
                float_r = r2 if r1_is_anchor else r1
                
                # Collect all detections where the anchor observed the floating robot's
                # tag — used by the consistency-based yaw disambig in resolve_yaw.
                _anchor_r = r1 if r1_is_anchor else r2
                _float_r  = r2 if r1_is_anchor else r1
                _all_dets = []
                for _de in parsed_tag_edges:
                    if _de['r1'] == _anchor_r and _de['r2'] == _float_r:
                        _pa = joint_pose_graph.nodes[_de['node_i']].pose
                        _pf = joint_pose_graph.nodes[_de['node_j']].pose
                        _all_dets.append((_de['tag_in_base'], _pa, _pf))

                # Resolve 4-face yaw ambiguity using starting-position consistency
                best_yaw_offset, coc_ok = resolve_yaw.resolve_yaw_from_odom(
                    tag_in_base,
                    pose_i if r1_is_anchor else pose_j,   # anchor pose
                    pose_j if r1_is_anchor else pose_i,   # floating pose
                    r1_is_anchor,
                    all_detections=_all_dets if len(_all_dets) >= 3 else None
                )

                # Store the resolved offset for loop closure wiring
                if r1_is_anchor:
                    resolved_yaw_offsets[(r1, r2)] = best_yaw_offset
                    resolved_yaw_offsets[(r2, r1)] = -best_yaw_offset
                else:
                    resolved_yaw_offsets[(r2, r1)] = best_yaw_offset
                    resolved_yaw_offsets[(r1, r2)] = -best_yaw_offset

                if coc_ok:
                    coc_succeeded_pairs.add((min(r1, r2), max(r1, r2)))
                
                cos_o, sin_o = np.cos(best_yaw_offset), np.sin(best_yaw_offset)
                R_offset = np.array([
                    [ cos_o, 0, sin_o],
                    [     0, 1,     0],
                    [-sin_o, 0, cos_o]
                ])
                
                raw_trans = np.eye(4)
                raw_trans[:3, :3] = tag_in_base[:3, :3] @ R_offset
                raw_trans[:3, 3] = tag_in_base[:3, 3]
                
                # Similarity transform: convert hypothesized base-frame relative pose to camera optical frame
                T_opt_to_base = np.array([
                    [ 0,  0,  1,  0],
                    [-1,  0,  0,  0],
                    [ 0, -1,  0,  0],
                    [ 0,  0,  0,  1]
                ])
                raw_trans_cam = np.linalg.inv(T_opt_to_base) @ raw_trans @ T_opt_to_base
                
                if r1_is_anchor:
                    ideal_pose_float = pose_i @ raw_trans_cam
                else:
                    ideal_pose_float = pose_j @ np.linalg.inv(raw_trans_cam)
                    
                target_xyz = ideal_pose_float[:3, 3]
                current_xyz = pose_j[:3, 3] if r1_is_anchor else pose_i[:3, 3]
                
                target_yaw = np.arctan2(ideal_pose_float[0, 2], ideal_pose_float[0, 0])
                current_yaw = np.arctan2(pose_j[0, 2] if r1_is_anchor else pose_i[0, 2], 
                                         pose_j[0, 0] if r1_is_anchor else pose_i[0, 0])
                yaw_shift = target_yaw - current_yaw
                
                cos_y, sin_y = np.cos(yaw_shift), np.sin(yaw_shift)
                R_shift = np.array([
                    [ cos_y, 0, sin_y],
                    [     0, 1,     0],
                    [-sin_y, 0, cos_y]
                ])
                
                translation_shift = np.linalg.norm(target_xyz - current_xyz)
                offset_float = edge['offset2'] if r1_is_anchor else edge['offset1']
                float_end = offset_float + len(all_kf_indices[float_r])

                # Procrustes SE(2) frame alignment: collect all detections where the
                # anchor robot's camera observed the float robot's tag.  For each such
                # detection the tag translation (independent of yaw ambiguity) gives the
                # float robot's approximate position in the anchor's world frame.  Fit a
                # 2-D rigid transform (XZ plane) via SVD to align float → anchor frame.
                T_base_to_opt = np.array([[ 0, -1,  0,  0],
                                           [ 0,  0, -1,  0],
                                           [ 1,  0,  0,  0],
                                           [ 0,  0,  0,  1]], dtype=float)
                proc_src = []   # float XZ positions in float's frame
                proc_dst = []   # corresponding expected XZ positions in anchor's frame
                for _det in parsed_tag_edges:
                    if _det['r1'] != anchor_r or _det['r2'] != float_r:
                        continue
                    _pa = joint_pose_graph.nodes[_det['node_i']].pose
                    _pf = joint_pose_graph.nodes[_det['node_j']].pose
                    _tb = _det['tag_in_base']
                    # Tag position in camera frame (translation only, yaw-ambiguity-free)
                    _tag_cam = T_base_to_opt[:3, :3] @ _tb[:3, 3]
                    # Expected float position in anchor's world frame
                    _exp = _pa[:3, :3] @ _tag_cam + _pa[:3, 3]
                    proc_src.append([_pf[0, 3], _pf[2, 3]])
                    proc_dst.append([_exp[0], _exp[2]])

                n_proc = len(proc_src)
                if n_proc >= 2:
                    src2 = np.array(proc_src)
                    dst2 = np.array(proc_dst)

                    # RANSAC to handle outlier detections (e.g. fixed lab tag 5 marker).
                    # Tests random 2-point SE(2) hypotheses, keeps the one with most inliers.
                    _rng = np.random.default_rng(42)
                    best_n_inliers = -1
                    best_mask = np.ones(n_proc, dtype=bool)
                    _inlier_thresh = 1.0   # metres
                    _n_ransac = min(200, n_proc * (n_proc - 1) // 2)
                    for _ in range(_n_ransac):
                        _idx = _rng.choice(n_proc, 2, replace=False)
                        _ss, _sd = src2[_idx], dst2[_idx]
                        _ms, _md = _ss.mean(0), _sd.mean(0)
                        _H = (_ss - _ms).T @ (_sd - _md)
                        _U, _, _Vt = np.linalg.svd(_H)
                        _Rc = _Vt.T @ _U.T
                        if np.linalg.det(_Rc) < 0:
                            _Vt[-1] *= -1
                            _Rc = _Vt.T @ _U.T
                        _tc = _md - _Rc @ _ms
                        _res = np.linalg.norm((src2 @ _Rc.T + _tc) - dst2, axis=1)
                        _mask = _res < _inlier_thresh
                        if _mask.sum() > best_n_inliers:
                            best_n_inliers = _mask.sum()
                            best_mask = _mask

                    # Refine with inliers
                    src_in = src2[best_mask]
                    dst_in = dst2[best_mask]
                    mu_s, mu_d = src_in.mean(0), dst_in.mean(0)
                    H = (src_in - mu_s).T @ (dst_in - mu_d)
                    U, _, Vt = np.linalg.svd(H)
                    R2 = Vt.T @ U.T
                    if np.linalg.det(R2) < 0:
                        Vt[-1] *= -1
                        R2 = Vt.T @ U.T
                    t2 = mu_d - R2 @ mu_s
                    yaw_deg = np.degrees(np.arctan2(R2[1, 0], R2[0, 0]))
                    R3d = np.array([[R2[0, 0], 0, R2[0, 1]],
                                    [0,        1, 0       ],
                                    [R2[1, 0], 0, R2[1, 1]]])

                    # Sanity check: verify the alignment is physically reasonable.
                    # Compute each robot's trajectory center and orbital radius from
                    # the current (pre-alignment) pose graph.  After Procrustes the
                    # float center should land within (r_anchor + r_float + 1.5m) of
                    # the anchor center.  Larger offsets indicate tag contamination
                    # (e.g. a fixed lab marker sharing tag 5 with AGV3).
                    offset_anchor = edge['offset1'] if r1_is_anchor else edge['offset2']
                    anchor_end    = offset_anchor + len(all_kf_indices[anchor_r])
                    _axz = np.array([[joint_pose_graph.nodes[_ni].pose[0,3],
                                      joint_pose_graph.nodes[_ni].pose[2,3]]
                                     for _ni in range(offset_anchor, anchor_end)])
                    _fxz = np.array([[joint_pose_graph.nodes[_ni].pose[0,3],
                                      joint_pose_graph.nodes[_ni].pose[2,3]]
                                     for _ni in range(offset_float, float_end)])
                    _ac = _axz.mean(0)
                    _fc = _fxz.mean(0)
                    _ra = float(np.mean(np.linalg.norm(_axz - _ac, axis=1)))
                    _rf = float(np.mean(np.linalg.norm(_fxz - _fc, axis=1)))
                    _aligned_fc = R2 @ _fc + t2
                    _center_dist = float(np.linalg.norm(_aligned_fc - _ac))
                    # BENCHMARK EDIT D: upstream capped the centre offset at r_anchor + r_float + 1.5 m (an S1 concentric-
                    # orbit assumption; on S4 it rejects correct alignments of robots in opposite corners). Generic
                    # arena-scale bound instead: slam.tag_constraints.max_alignment_centre_m (default 12 m, 9 x 7 m arena).
                    _max_center  = float(cfg.get("slam", {}).get("tag_constraints", {}).get("max_alignment_centre_m", 12.0))

                    if _center_dist > _max_center:
                        # BENCHMARK EDIT A: upstream moved the float robot so its trajectory centre coincided with the
                        # anchor's ("concentric circles share one center") — an S1 layout prior the robots never
                        # measured. Here an implausible alignment is REJECTED: the float robot is not moved.
                        print(f"    [WARN] Procrustes places R{float_r} center {_center_dist:.1f}m "
                              f"from R{anchor_r} (max {_max_center:.1f}m) — alignment rejected, robot left unaligned")
                    else:
                        for _ni in range(offset_float, float_end):
                            _p = joint_pose_graph.nodes[_ni].pose.copy()
                            xz = np.array([_p[0, 3], _p[2, 3]])
                            xz_new = R2 @ xz + t2
                            _p[0, 3] = xz_new[0]; _p[2, 3] = xz_new[1]
                            _p[:3, :3] = R3d @ _p[:3, :3]
                            joint_pose_graph.nodes[_ni].pose = _p
                        print(f"    -> Robots {float_r}<->{anchor_r}: Procrustes SE(2)+RANSAC "
                              f"t=[{t2[0]:.3f}, {t2[1]:.3f}]m yaw={yaw_deg:.1f}° "
                              f"({best_n_inliers}/{n_proc} inliers, {float_end - offset_float} nodes)")
                else:
                    # Insufficient anchor-detects-float data: keep the graph connected,
                    # but avoid injecting a potentially wrong manual translation.
                    print(f"    -> Robots {float_r}<->{anchor_r}: insufficient Procrustes support "
                          f"({n_proc} anchor-det-float dets), skipping manual pose shift")

                shifted_robots.add(float_r)
                
                found_edge = True
                break # Break out of the loop to restart the search from the earliest edge with the new shifted_robots set
                
        if not found_edge:
            print("    [WARN] Graph is completely disconnected! Some robots cannot be globally aligned.")
            break # No more connected components

    # Pass 2.5: Resolve yaw for ALL robot pairs, not just spanning-tree pairs.
    # The spanning tree only processes the minimum set of edges to connect the graph.
    # Pairs not in the spanning tree get no resolved yaw offset; without this pass
    # they default to 0° which may be wrong. With absolute odom initialization the
    # odom-based disambiguation is reliable for every pair.
    T_opt_to_base_p25 = np.array([
        [ 0,  0,  1,  0],
        [-1,  0,  0,  0],
        [ 0, -1,  0,  0],
        [ 0,  0,  0,  1]
    ])
    all_robot_pairs = set()
    first_edge_per_pair = {}
    for edge in parsed_tag_edges:
        pk = (min(edge['r1'], edge['r2']), max(edge['r1'], edge['r2']))
        all_robot_pairs.add(pk)
        if pk not in first_edge_per_pair:
            first_edge_per_pair[pk] = edge

    for pk in all_robot_pairs:
        if (pk[0], pk[1]) in resolved_yaw_offsets or (pk[1], pk[0]) in resolved_yaw_offsets:
            continue  # already resolved by spanning tree
        e = first_edge_per_pair[pk]
        r1, r2 = e['r1'], e['r2']
        ni, nj = e['node_i'], e['node_j']
        pose_anchor = joint_pose_graph.nodes[ni].pose
        pose_float  = joint_pose_graph.nodes[nj].pose
        r1_is_anchor = True  # r1 is always node_i in parsed_tag_edges
        yaw_off, ok = resolve_yaw.resolve_yaw_from_odom(
            e['tag_in_base'], pose_anchor, pose_float, r1_is_anchor)
        resolved_yaw_offsets[(r1, r2)] = yaw_off
        resolved_yaw_offsets[(r2, r1)] = -yaw_off
        if ok:
            coc_succeeded_pairs.add(pk)
        print(f"    [Pass 2.5] Pair ({r1},{r2}): yaw={np.degrees(yaw_off):.1f}°  ok={ok}")

    # Pass 2.6: Compute per-robot orbital radii from raw odom data.
    # Used by Pass 3 to reject tag detections that are geometrically impossible
    # (e.g., fixed lab markers sharing an AprilTag ID with a robot-mounted tag).
    # NOTE: No orbit-centre alignment is performed here — the spanning tree (Pass 2)
    # already brought all robots into Robot 0's reference frame using actual tag
    # measurements.  Artificially forcing shared orbit centres would manufacture
    # concentricity that the sensor data should determine on its own.

    _T_ros_to_cam_fc = np.array([
        [ 0, -1,  0,  0],
        [ 0,  0, -1,  0],
        [ 1,  0,  0,  0],
        [ 0,  0,  0,  1]
    ])
    _T_cam_to_ros_fc = np.linalg.inv(_T_ros_to_cam_fc)

    def _odom_mean_xz(data_dir):
        """Return (mean_x, mean_z) of a robot's full odom trajectory in camera optical frame."""
        odom_path = os.path.join(data_dir, "odom.txt")
        if not os.path.isfile(odom_path):
            return None
        from scipy.spatial.transform import Rotation as _Rot
        xs, zs = [], []
        with open(odom_path) as _f:
            for _line in _f:
                if _line.startswith('#') or not _line.strip():
                    continue
                _p = _line.split()
                if len(_p) < 8:
                    continue
                _tx, _ty, _tz = float(_p[1]), float(_p[2]), float(_p[3])
                _qx, _qy, _qz, _qw = float(_p[4]), float(_p[5]), float(_p[6]), float(_p[7])
                _T_ros = np.eye(4)
                _T_ros[:3, :3] = _Rot.from_quat([_qx, _qy, _qz, _qw]).as_matrix()
                _T_ros[:3, 3] = [_tx, _ty, _tz]
                _T_cam = _T_ros_to_cam_fc @ _T_ros @ _T_cam_to_ros_fc
                xs.append(_T_cam[0, 3])
                zs.append(_T_cam[2, 3])
        if not xs:
            return None
        return float(np.mean(xs)), float(np.mean(zs))

    _orbital_radii = []
    for _r in range(len(data_dirs)):
        _odom_result = _odom_mean_xz(data_dirs[_r])
        _cx_r, _cz_r = (_odom_result if _odom_result else (0.0, 0.0))
        _odom_path = os.path.join(data_dirs[_r], "odom.txt")
        _radii_samples = []
        if os.path.isfile(_odom_path):
            from scipy.spatial.transform import Rotation as _Rot2
            with open(_odom_path) as _f2:
                for _l2 in _f2:
                    if _l2.startswith('#') or not _l2.strip(): continue
                    _p2 = _l2.split()
                    if len(_p2) < 8: continue
                    _T2 = np.eye(4)
                    _T2[:3,:3] = _Rot2.from_quat([float(_p2[4]),float(_p2[5]),float(_p2[6]),float(_p2[7])]).as_matrix()
                    _T2[:3,3]  = [float(_p2[1]),float(_p2[2]),float(_p2[3])]
                    _T2c = _T_ros_to_cam_fc @ _T2 @ _T_cam_to_ros_fc
                    _radii_samples.append(np.sqrt((_T2c[0,3]-_cx_r)**2 + (_T2c[2,3]-_cz_r)**2))
        _orbital_radii.append(float(np.mean(_radii_samples)) if _radii_samples else 1.0)

    print("    [Pass 2.6] Orbital radii (from odom): " + ", ".join(f"R{_r}={_orbital_radii[_r]:.3f}m" for _r in range(len(data_dirs))))

    # Pass 3: Wire the constraints using the newly aligned global maps.
    # Group edges by robot pair, uniformly subsample to max N per pair, and use
    # a soft information matrix so these cross-robot hints don't dominate GBP.
    max_per_pair = cfg["slam"].get("loop_closure", {}).get("inter_robot_max_constraints", 15)
    _inter_tag_info = float(cfg["slam"].get("loop_closure", {}).get("inter_robot_tag_info", 8.0))

    # Deduplicate by node pair
    seen_node_pairs = set()
    deduped_tag_edges = []
    for edge in parsed_tag_edges:
        pk = (edge['node_i'], edge['node_j'])
        if pk not in seen_node_pairs:
            seen_node_pairs.add(pk)
            deduped_tag_edges.append(edge)

    # Group by robot pair
    edges_by_pair = {}
    for edge in deduped_tag_edges:
        pk = (min(edge['r1'], edge['r2']), max(edge['r1'], edge['r2']))
        edges_by_pair.setdefault(pk, []).append(edge)

    T_opt_to_base = np.array([
        [ 0,  0,  1,  0],
        [-1,  0,  0,  0],
        [ 0, -1,  0,  0],
        [ 0,  0,  0,  1]
    ])

    n_filtered_dist = 0
    n_filtered_residual = 0
    _RESIDUAL_THRESH = 10.0  # loose pre-RBA gate; tight re-filter happens after RBA step 4.7
    for pk, pair_edges in edges_by_pair.items():
        r_a, r_b = pk
        # Maximum physically possible inter-robot distance for this pair.
        # Lab investigation revealed fixed AprilTag markers in the environment share
        # IDs with robot-mounted tags; those always appear at distances far beyond
        # the orbit geometry.  Filter any detection whose tag distance exceeds
        # 130% of the theoretical maximum (orbital_radius_a + orbital_radius_b).
        # BENCHMARK EDIT B: upstream discarded sightings beyond 1.3 x (sum of the two robots' orbit radii), an S1
        # concentric-orbit prior added because fixed lab tags once shared IDs with robot tags. Replaced by a generic
        # sensor-range gate (config slam.tag_constraints.max_range_m, default 4.0 m).
        max_valid_dist = float(cfg.get("slam", {}).get("tag_constraints", {}).get("max_range_m", 4.0))

        # Filter by distance
        dist_filtered = []
        for edge in pair_edges:
            t_raw = (np.linalg.inv(T_opt_to_base) @ edge['tag_in_base'])[:3, 3]
            if np.linalg.norm(t_raw) <= max_valid_dist:
                dist_filtered.append(edge)
            else:
                n_filtered_dist += 1

        if not dist_filtered:
            continue

        # Residual filter: after spanning-tree frame alignment the node poses are
        # approximately in a common frame.  Compute the geometric residual between
        # the tag measurement and the actual relative position of the two nodes.
        # Constraints with residual > _RESIDUAL_THRESH are outliers (wrong-tag
        # detections or detections far from the alignment keyframe).
        residual_filtered = []
        for edge in dist_filtered:
            node_i, node_j = edge['node_i'], edge['node_j']
            t_in_cam = (np.linalg.inv(T_opt_to_base) @ edge['tag_in_base'])[:3, 3]
            Xi = joint_pose_graph.nodes[node_i].pose
            Xj = joint_pose_graph.nodes[node_j].pose
            # Actual position of Robot j in Robot i's camera frame
            t_actual = Xi[:3, :3].T @ (Xj[:3, 3] - Xi[:3, 3])
            xz_residual = np.sqrt((t_actual[0] - t_in_cam[0])**2 + (t_actual[2] - t_in_cam[2])**2)
            if xz_residual <= _RESIDUAL_THRESH:
                residual_filtered.append(edge)
            else:
                n_filtered_residual += 1

        if not residual_filtered:
            continue

        if len(residual_filtered) > max_per_pair:
            stride = len(residual_filtered) / max_per_pair
            residual_filtered = [residual_filtered[int(i * stride)] for i in range(max_per_pair)]

        for edge in residual_filtered:
            node_i, node_j = edge['node_i'], edge['node_j']
            tag_in_base = edge['tag_in_base']

            # Position-only constraint: tag translation gives Robot j's position in
            # Robot i's camera frame.  Tag rotation = tag FACE orientation, not Robot j's
            # heading, so zero rotation information weight to avoid false chi2.
            t_in_cam = (np.linalg.inv(T_opt_to_base) @ tag_in_base)[:3, 3]
            trans = np.eye(4)
            trans[:3, 3] = t_in_cam
            trans = project_to_se2(trans)  # zero out Y-translation (floor robots)
            # Use uniform information weight — GBP's own per-factor Cauchy kernel
            # dynamically downweights outliers as the graph converges, so static
            # pre-weighting based on the (imperfect) initial alignment is harmful:
            # it permanently kills valid constraints that merely start far from
            # their final position.
            info = np.diag([_inter_tag_info, 0., _inter_tag_info, 0., 0., 0.])

            joint_pose_graph.edges.append(
                o3d.pipelines.registration.PoseGraphEdge(
                    node_i, node_j, trans, info, uncertain=True
                )
            )
            _rba_tag_edges.append((node_i, node_j, edge['r1'], edge['r2'],
                                   trans.copy(), info.copy()))
            n_inter_loops += 1

    print(f"  ✓  Wired {n_inter_loops} inter-robot AprilTag loop closures "
          f"({max_per_pair} max per pair, soft weight, "
          f"{n_filtered_dist} filtered by distance, "
          f"{n_filtered_residual} filtered by residual>{_RESIDUAL_THRESH}m)")

    # 4.5. Visual inter-robot loop closures
    lc_cfg_joint = cfg["slam"].get("loop_closure", {})
    if lc_cfg_joint.get("visual_inter_robot_enabled", lc_cfg_joint.get("enabled", True)):
        print("\n[4.5] Detecting visual inter-robot loop closures...")
        visual_ir_edges = detect_inter_robot_visual_lc(
            joint_pose_graph, all_pairs, all_kf_indices,
            all_intrinsics, all_dist_coeffs, cfg
        )
        for ni, nj, lc_trans, lc_info in visual_ir_edges:
            joint_pose_graph.edges.append(
                o3d.pipelines.registration.PoseGraphEdge(
                    ni, nj, lc_trans, lc_info, uncertain=True
                )
            )
        print(f"  ✓  Added {len(visual_ir_edges)} visual inter-robot loop closures")

    # 4.7 Rigid-body alignment: solve for per-robot XZ translations that
    # minimise all inter-robot constraint residuals simultaneously.
    # All 4 robots are free variables (8 DOF total). A soft centroid anchor
    # (weight 1e-4) prevents global drift without freezing any single robot.
    # Purely derived from wired sensor constraints — no geometric assumptions.
    print("\n[4.7] Rigid-body inter-robot alignment...")
    _node_to_robot = {}
    _rob_offsets = []
    _off = 0
    for _r in range(len(all_kf_indices)):
        _rob_offsets.append(_off)
        for _ni in range(_off, _off + len(all_kf_indices[_r])):
            _node_to_robot[_ni] = _r
        _off += len(all_kf_indices[_r])

    # Use all inter-robot edges from the pose graph for RBA (tag + visual LC).
    _inter_edges = []
    for _edge in joint_pose_graph.edges:
        _ni, _nj = _edge.source_node_id, _edge.target_node_id
        _ra = _node_to_robot.get(_ni, -1)
        _rb = _node_to_robot.get(_nj, -1)
        if _ra != _rb and _ra >= 0 and _rb >= 0:
            _inter_edges.append((_ni, _nj, _ra, _rb,
                                  np.asarray(_edge.transformation),
                                  np.asarray(_edge.information)))
    print(f"  [RBA] Using {len(_inter_edges)} inter-robot edges (tag + visual LC)")

    if _inter_edges:
        _n_robots   = len(all_kf_indices)
        _anchor_rob = 0   # Robot 0: anchor (consistent with Procrustes reference frame)
        _free_robs  = [r for r in range(_n_robots) if r != _anchor_rob]
        _var_map    = {r: 2 * i for i, r in enumerate(_free_robs)}  # robot → var index
        _n_vars     = 2 * len(_free_robs)
        _A = np.eye(_n_vars) * 1e-6   # small ridge to keep system non-singular
        _b = np.zeros(_n_vars)

        for _ni, _nj, _ra, _rb, _trans, _info in _inter_edges:
            _Xi = joint_pose_graph.nodes[_ni].pose
            _Xj = joint_pose_graph.nodes[_nj].pose
            _expected = _Xi[:3, :3] @ _trans[:3, 3] + _Xi[:3, 3]
            _e = np.array([_Xj[0, 3] - _expected[0],
                           _Xj[2, 3] - _expected[2]])
            _w = np.array([_info[0, 0], _info[2, 2]])

            _ra_free = _ra in _var_map
            _rb_free = _rb in _var_map
            if _ra_free:
                _ia = _var_map[_ra]
                _A[_ia:_ia+2, _ia:_ia+2] += np.diag(_w)
                _b[_ia:_ia+2] += _w * _e
            if _rb_free:
                _ib = _var_map[_rb]
                _A[_ib:_ib+2, _ib:_ib+2] += np.diag(_w)
                _b[_ib:_ib+2] -= _w * _e
            if _ra_free and _rb_free:
                _ia, _ib = _var_map[_ra], _var_map[_rb]
                _A[_ia:_ia+2, _ib:_ib+2] -= np.diag(_w)
                _A[_ib:_ib+2, _ia:_ia+2] -= np.diag(_w)

        _delta = np.linalg.solve(_A, _b)

        print(f"  [RBA] Robot {_anchor_rob}: Δx=+0.000m  Δz=+0.000m  (anchor)")
        for _r in _free_robs:
            _dx = float(_delta[_var_map[_r]])
            _dz = float(_delta[_var_map[_r] + 1])
            _start = _rob_offsets[_r]
            _end   = _start + len(all_kf_indices[_r])
            for _ni in range(_start, _end):
                _p = joint_pose_graph.nodes[_ni].pose.copy()
                _p[0, 3] += _dx
                _p[2, 3] += _dz
                joint_pose_graph.nodes[_ni].pose = _p
            print(f"  [RBA] Robot {_r}: Δx={_dx:+.3f}m  Δz={_dz:+.3f}m")
    else:
        print("  [RBA] No inter-robot edges found — skipping")

    # Post-RBA re-filter: drop inter-robot edges whose XZ residual exceeds threshold.
    # Use a looser threshold when initial yaw alignment is uncertain (e.g. lawnmower).
    _POST_RBA_THRESH = float(cfg.get("slam", {}).get("loop_closure", {}).get(
        "post_rba_residual_threshold", 1.0))
    _kept_edges = []
    _dropped_post_rba = 0
    _kept_inter = 0
    _pair_kept = {}   # (ra, rb) -> count of kept inter-robot edges
    for _edge in joint_pose_graph.edges:
        _ni, _nj = _edge.source_node_id, _edge.target_node_id
        _ra = _node_to_robot.get(_ni, -1)
        _rb = _node_to_robot.get(_nj, -1)
        if _ra == _rb:
            _kept_edges.append(_edge)
            continue
        # Inter-robot edge: evaluate post-RBA residual
        _Xi = joint_pose_graph.nodes[_ni].pose
        _Xj = joint_pose_graph.nodes[_nj].pose
        _trans = np.asarray(_edge.transformation)
        _expected = _Xi[:3, :3] @ _trans[:3, 3] + _Xi[:3, 3]
        _xz_res = float(np.sqrt((_Xj[0, 3] - _expected[0])**2 + (_Xj[2, 3] - _expected[2])**2))
        if _xz_res <= _POST_RBA_THRESH:
            _kept_edges.append(_edge)
            _kept_inter += 1
            _pk = (min(_ra, _rb), max(_ra, _rb))
            _pair_kept[_pk] = _pair_kept.get(_pk, 0) + 1
        else:
            _dropped_post_rba += 1
    _filtered_pg = o3d.pipelines.registration.PoseGraph()
    for _node in joint_pose_graph.nodes:
        _filtered_pg.nodes.append(_node)
    for _edge in _kept_edges:
        _filtered_pg.edges.append(_edge)
    joint_pose_graph = _filtered_pg
    print(f"  [RBA] Post-RBA edge filter: kept {_kept_inter} inter-robot edges, "
          f"dropped {_dropped_post_rba} (residual>{_POST_RBA_THRESH}m)")
    for _pk in sorted(_pair_kept):
        print(f"    [RBA]   R{_pk[0]}↔R{_pk[1]}: {_pair_kept[_pk]} edges kept")

    # [4.8] Room landmark tags — fixed room markers as absolute position anchors.
    # Only active when slam.landmark_tags is set; completely bypassed otherwise.
    _landmark_anchor_nodes = set()
    _landmark_tag_ids = set(int(t) for t in cfg.get("slam", {}).get("landmark_tags", []))

    if _landmark_tag_ids:
        print(f"\n[4.8] Adding room landmark tags {sorted(_landmark_tag_ids)} as absolute anchors...")
        _lm_info_val = float(cfg.get("slam", {}).get("landmark_info", 20.0))
        _T_opt_to_base_lm = np.array([[0,0,1,0],[-1,0,0,0],[0,-1,0,0],[0,0,0,1]], dtype=float)

        # Collect all detections of landmark tag IDs from every robot's tags.txt
        _lm_obs = {}  # tag_id -> list of (global_node_idx, T_apriltag_in_cam)
        for _ri, _dd in enumerate(data_dirs):
            _tfile = os.path.join(_dd, "tags.txt")
            if not os.path.isfile(_tfile):
                continue
            _rob_offset = sum(len(all_kf_indices[k]) for k in range(_ri))
            _kf_ts = np.array(all_kf_timestamps[_ri])
            with open(_tfile) as _tf:
                for _ln in _tf:
                    if _ln.startswith('#') or not _ln.strip(): continue
                    _pp = _ln.split()
                    if len(_pp) < 9: continue
                    _tid = int(_pp[1])
                    if _tid not in _landmark_tag_ids: continue
                    _ts = float(_pp[0])
                    _idx = int(np.argmin(np.abs(_kf_ts - _ts)))
                    if abs(_kf_ts[_idx] - _ts) > 0.5: continue
                    _T_ap = np.eye(4)
                    _T_ap[:3, :3] = Rotation.from_quat([float(_pp[5]), float(_pp[6]),
                                                         float(_pp[7]), float(_pp[8])]).as_matrix()
                    _T_ap[:3, 3] = [float(_pp[2]), float(_pp[3]), float(_pp[4])]
                    _lm_obs.setdefault(_tid, []).append((_rob_offset + _idx, _T_ap))

        # For each landmark, estimate world position and add to graph
        for _tid, _obs in sorted(_lm_obs.items()):
            if len(_obs) < 3:
                print(f"  Tag {_tid}: only {len(_obs)} observations — skipping")
                continue

            # Average world position from all observations using current robot poses
            _wps = []
            for _gn, _T_ap in _obs:
                _rp = joint_pose_graph.nodes[_gn].pose
                _wps.append(_rp[:3, :3] @ _T_ap[:3, 3] + _rp[:3, 3])
            _mean_wp = np.mean(_wps, axis=0)

            _T_lm = np.eye(4)
            _T_lm[0, 3] = _mean_wp[0]
            _T_lm[2, 3] = _mean_wp[2]
            _lm_idx = len(joint_pose_graph.nodes)
            joint_pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(_T_lm))
            _landmark_anchor_nodes.add(_lm_idx)

            # Subsample edges (max 100 per landmark to keep graph manageable)
            _step = max(1, len(_obs) // 100)
            _n_added = 0
            for _gn, _T_ap in _obs[::_step]:
                _edge = o3d.pipelines.registration.PoseGraphEdge(
                    source_node_id=_gn,
                    target_node_id=_lm_idx,
                    transformation=project_to_se2(_T_ap),
                    information=np.diag([_lm_info_val, 0., _lm_info_val, 0., 0., 0.]),
                    uncertain=True
                )
                joint_pose_graph.edges.append(_edge)
                _n_added += 1

            print(f"  Tag {_tid}: {len(_obs)} obs → node {_lm_idx} at "
                  f"({_mean_wp[0]:.2f}, {_mean_wp[2]:.2f})  [{_n_added} edges]")

        print(f"  ✓  {len(_landmark_anchor_nodes)} landmark nodes added  "
              f"(graph now: {len(joint_pose_graph.nodes)} nodes, "
              f"{len(joint_pose_graph.edges)} edges)")

    # 5. Global Optimisation — two-pass: GBP → RBA → GBP
    # Pass 1: warm up GBP from the RBA-aligned starting point
    _half_iters = max(1, cfg["slam"].get("gbp_joint_iterations", 100) // 2)
    print("\n[5.1] Joint pose graph optimisation (pass 1)...")
    _tmp_cfg = {**cfg, "slam": {**cfg["slam"], "gbp_joint_iterations": _half_iters}}
    joint_pose_graph = optimise_pose_graph(joint_pose_graph, _tmp_cfg, joint=True,
                                           extra_anchors=_landmark_anchor_nodes)

    # Pass 1.5: second RBA using post-GBP poses — corrects residual center offset
    print("\n[5.2] Second rigid-body alignment pass (post-GBP)...")
    _inter_edges2 = []
    for _edge in joint_pose_graph.edges:
        _ni2, _nj2 = _edge.source_node_id, _edge.target_node_id
        _ra2 = _node_to_robot.get(_ni2, -1)
        _rb2 = _node_to_robot.get(_nj2, -1)
        if _ra2 != _rb2 and _ra2 >= 0 and _rb2 >= 0:
            _inter_edges2.append((_ni2, _nj2, _ra2, _rb2,
                                   np.asarray(_edge.transformation),
                                   np.asarray(_edge.information)))
    if _inter_edges2:
        _n_robots2  = len(all_kf_indices)
        _anchor2    = 0
        _free2      = [r for r in range(_n_robots2) if r != _anchor2]
        _vmap2      = {r: 2 * i for i, r in enumerate(_free2)}
        _nv2        = 2 * len(_free2)
        _A2 = np.eye(_nv2) * 1e-6
        _b2 = np.zeros(_nv2)
        for _ni2, _nj2, _ra2, _rb2, _tr2, _inf2 in _inter_edges2:
            _Xi2 = joint_pose_graph.nodes[_ni2].pose
            _Xj2 = joint_pose_graph.nodes[_nj2].pose
            _exp2 = _Xi2[:3, :3] @ _tr2[:3, 3] + _Xi2[:3, 3]
            _e2  = np.array([_Xj2[0, 3] - _exp2[0], _Xj2[2, 3] - _exp2[2]])
            _w2  = np.array([_inf2[0, 0], _inf2[2, 2]])
            if _ra2 in _vmap2:
                _ia2 = _vmap2[_ra2]
                _A2[_ia2:_ia2+2, _ia2:_ia2+2] += np.diag(_w2)
                _b2[_ia2:_ia2+2] += _w2 * _e2
            if _rb2 in _vmap2:
                _ib2 = _vmap2[_rb2]
                _A2[_ib2:_ib2+2, _ib2:_ib2+2] += np.diag(_w2)
                _b2[_ib2:_ib2+2] -= _w2 * _e2
            if _ra2 in _vmap2 and _rb2 in _vmap2:
                _ia2, _ib2 = _vmap2[_ra2], _vmap2[_rb2]
                _A2[_ia2:_ia2+2, _ib2:_ib2+2] -= np.diag(_w2)
                _A2[_ib2:_ib2+2, _ia2:_ia2+2] -= np.diag(_w2)
        _delta2 = np.linalg.solve(_A2, _b2)
        _MAX_RBA2_SHIFT = 1.5  # skip RBA2 if any robot needs >1.5m bulk correction
        _max_shift2 = max(
            np.linalg.norm([float(_delta2[_vmap2[_r2]]), float(_delta2[_vmap2[_r2]+1])])
            for _r2 in _free2
        ) if _free2 else 0.0
        _rba2_applied = False
        if _max_shift2 > _MAX_RBA2_SHIFT:
            print(f"  [RBA2] Skipping shift — max correction {_max_shift2:.3f}m exceeds "
                  f"{_MAX_RBA2_SHIFT}m (keeping all existing inter-robot edges)")
        else:
            _rba2_applied = True
            print(f"  [RBA2] Robot {_anchor2}: Δx=+0.000m  Δz=+0.000m  (anchor)")
            for _r2 in _free2:
                _dx2 = float(_delta2[_vmap2[_r2]])
                _dz2 = float(_delta2[_vmap2[_r2] + 1])
                _s2, _end2 = _rob_offsets[_r2], _rob_offsets[_r2] + len(all_kf_indices[_r2])
                for _ni2 in range(_s2, _end2):
                    _p2 = joint_pose_graph.nodes[_ni2].pose.copy()
                    _p2[0, 3] += _dx2
                    _p2[2, 3] += _dz2
                    joint_pose_graph.nodes[_ni2].pose = _p2
                print(f"  [RBA2] Robot {_r2}: Δx={_dx2:+.3f}m  Δz={_dz2:+.3f}m")

        # Post-filter: only re-filter if RBA2 shift was actually applied.
        # If RBA2 was skipped, preserving all inter-robot edges is better than
        # dropping them all (they'd all fail the threshold since poses weren't moved).
        if _rba2_applied:
            _kept2, _dropped2, _kinter2 = [], 0, 0
            _pair_kept2 = {}
            for _edge in joint_pose_graph.edges:
                _ni2, _nj2 = _edge.source_node_id, _edge.target_node_id
                _ra2 = _node_to_robot.get(_ni2, -1)
                _rb2 = _node_to_robot.get(_nj2, -1)
                if _ra2 == _rb2 or _ra2 < 0 or _rb2 < 0:
                    _kept2.append(_edge)
                    continue
                _Xi2 = joint_pose_graph.nodes[_ni2].pose
                _Xj2 = joint_pose_graph.nodes[_nj2].pose
                _tr2 = np.asarray(_edge.transformation)
                _exp2 = _Xi2[:3, :3] @ _tr2[:3, 3] + _Xi2[:3, 3]
                _r2 = float(np.sqrt((_Xj2[0,3]-_exp2[0])**2 + (_Xj2[2,3]-_exp2[2])**2))
                if _r2 <= _POST_RBA_THRESH:
                    _kept2.append(_edge)
                    _kinter2 += 1
                    _pk2 = (min(_ra2, _rb2), max(_ra2, _rb2))
                    _pair_kept2[_pk2] = _pair_kept2.get(_pk2, 0) + 1
                else:
                    _dropped2 += 1
            _pg2 = o3d.pipelines.registration.PoseGraph()
            for _nd in joint_pose_graph.nodes: _pg2.nodes.append(_nd)
            for _ed in _kept2:               _pg2.edges.append(_ed)
            joint_pose_graph = _pg2
            print(f"  [RBA2] Post-filter: kept {_kinter2} inter-robot edges, "
                  f"dropped {_dropped2} (residual>{_POST_RBA_THRESH}m)")
            for _pk2 in sorted(_pair_kept2):
                print(f"    [RBA2]   R{_pk2[0]}↔R{_pk2[1]}: {_pair_kept2[_pk2]} edges kept")
    else:
        print("  [RBA2] No inter-robot edges found — skipping second pass")

    # [5.2.5] Re-estimate landmark positions from post-Pass-1 robot poses.
    # After 150 GBP iterations, robot poses have improved significantly. Re-anchoring
    # landmarks at their updated world positions reduces Pass-2 landmark chi2.
    if _landmark_anchor_nodes:
        print("\n[5.2.5] Re-estimating landmark anchor positions from post-pass-1 poses...")
        for _lm_idx in sorted(_landmark_anchor_nodes):
            _lm_edges = [_e for _e in joint_pose_graph.edges
                         if _e.target_node_id == _lm_idx]
            if not _lm_edges:
                continue
            _new_wps = []
            for _le in _lm_edges:
                _rn = _le.source_node_id
                _rp = joint_pose_graph.nodes[_rn].pose
                _T_ap = np.asarray(_le.transformation)
                _new_wps.append(_rp[:3, :3] @ _T_ap[:3, 3] + _rp[:3, 3])
            _new_mean = np.mean(_new_wps, axis=0)
            _new_T = joint_pose_graph.nodes[_lm_idx].pose.copy()
            _old_x, _old_z = _new_T[0, 3], _new_T[2, 3]
            _new_T[0, 3] = _new_mean[0]
            _new_T[2, 3] = _new_mean[2]
            joint_pose_graph.nodes[_lm_idx].pose = _new_T
            print(f"  Node {_lm_idx}: ({_old_x:.2f},{_old_z:.2f}) → "
                  f"({_new_mean[0]:.2f},{_new_mean[2]:.2f})")

    # [5.2.6] IntraLC outlier rejection using post-Pass-1 poses.
    # Any IntraLC edge whose residual is above max(cfg_thresh, 3×median) is removed
    # before Pass 2 so GBP never has to fight bad constraints for 300 iterations.
    _intra_max_chi2 = float(cfg["slam"].get("loop_closure", {}).get("intra_max_chi2", 15.0))
    _n_edges_pre = len(joint_pose_graph.edges)
    _intra_idx_chi2 = []
    for _ei in range(_n_edges_pre):
        _e = joint_pose_graph.edges[_ei]
        _ni, _nj = _e.source_node_id, _e.target_node_id
        _ra = _node_to_robot.get(_ni, -1)
        _rb = _node_to_robot.get(_nj, -1)
        if _ra < 0 or _rb < 0 or _ra != _rb or abs(_ni - _nj) == 1:
            continue
        _Xi = joint_pose_graph.nodes[_ni].pose
        _Xj = joint_pose_graph.nodes[_nj].pose
        _Te = np.asarray(_e.transformation)
        _Om = np.asarray(_e.information)
        _exp_p = _Xi[:3, :3] @ _Te[:3, 3] + _Xi[:3, 3]
        _dx = _Xj[0, 3] - _exp_p[0]
        _dz = _Xj[2, 3] - _exp_p[2]
        _c  = _Om[0, 0] * _dx**2 + _Om[2, 2] * _dz**2
        _intra_idx_chi2.append((_ei, _c))
    if _intra_idx_chi2:
        _median_lc_chi2 = float(np.median([c for _, c in _intra_idx_chi2]))
        _rej_thresh = max(_intra_max_chi2, 3.0 * _median_lc_chi2)
        _drop_ei = {ei for ei, c in _intra_idx_chi2 if c > _rej_thresh}
        if _drop_ei:
            _pg_clean = o3d.pipelines.registration.PoseGraph()
            for _nd in joint_pose_graph.nodes: _pg_clean.nodes.append(_nd)
            for _ei in range(_n_edges_pre):
                if _ei not in _drop_ei:
                    _pg_clean.edges.append(joint_pose_graph.edges[_ei])
            joint_pose_graph = _pg_clean
            print(f"\n[5.2.6] IntraLC outlier rejection (thresh={_rej_thresh:.2f}, "
                  f"median={_median_lc_chi2:.2f}):")
            print(f"  Dropped {len(_drop_ei)} outlier IntraLC edges, "
                  f"kept {len(_intra_idx_chi2) - len(_drop_ei)}")
        else:
            print(f"\n[5.2.6] IntraLC outlier rejection: all {len(_intra_idx_chi2)} "
                  f"edges within threshold ({_rej_thresh:.2f})")

    # Pass 2: final GBP from the re-aligned starting point — use full iteration budget
    print("\n[5.3] Joint pose graph optimisation (pass 2)...")
    joint_pose_graph = optimise_pose_graph(joint_pose_graph, cfg, joint=True,
                                           extra_anchors=_landmark_anchor_nodes)

    # [5.4] Chi2 breakdown by edge category
    print("\n[5.4] Chi2 breakdown by edge category...")
    _chi2_odom, _chi2_lc, _chi2_inter, _chi2_lm = 0.0, 0.0, 0.0, 0.0
    _n_odom, _n_lc, _n_inter, _n_lm = 0, 0, 0, 0
    for _edge in joint_pose_graph.edges:
        _ni, _nj = _edge.source_node_id, _edge.target_node_id
        _ra = _node_to_robot.get(_ni, -1)
        _rb = _node_to_robot.get(_nj, -1)
        _Xi = joint_pose_graph.nodes[_ni].pose
        _Xj = joint_pose_graph.nodes[_nj].pose
        _T  = np.asarray(_edge.transformation)
        _Om = np.asarray(_edge.information)
        _exp = _Xi[:3, :3] @ _T[:3, 3] + _Xi[:3, 3]
        _dx = _Xj[0, 3] - _exp[0]
        _dz = _Xj[2, 3] - _exp[2]
        _c  = _Om[0, 0] * _dx**2 + _Om[2, 2] * _dz**2
        if _ra < 0 or _rb < 0:                   # landmark edge
            _chi2_lm += _c; _n_lm += 1
        elif _ra != _rb:                           # inter-robot
            _chi2_inter += _c; _n_inter += 1
        elif abs(_ni - _nj) == 1:                 # sequential odometry
            _chi2_odom += _c; _n_odom += 1
        else:                                      # intra-robot loop closure
            _chi2_lc += _c; _n_lc += 1
    _total = _chi2_odom + _chi2_lc + _chi2_inter + _chi2_lm
    _pct = lambda x: f"{100*x/_total:.1f}%" if _total > 0 else "N/A"
    print(f"  Odometry  ({_n_odom:4d} edges): chi2 = {_chi2_odom:10.2f}  ({_pct(_chi2_odom)})")
    print(f"  IntraLC   ({_n_lc:4d} edges): chi2 = {_chi2_lc:10.2f}  ({_pct(_chi2_lc)})")
    print(f"  InterRobot({_n_inter:4d} edges): chi2 = {_chi2_inter:10.2f}  ({_pct(_chi2_inter)})")
    print(f"  Landmark  ({_n_lm:4d} edges): chi2 = {_chi2_lm:10.2f}  ({_pct(_chi2_lm)})")
    print(f"  Total XZ chi2: {_total:.2f}")

    # [5.5] Optional Pass 3: re-estimate landmarks from post-pass-2 poses, then final GBP.
    _extra_passes = cfg["slam"].get("gbp_extra_passes", 0)
    if _extra_passes > 0 and _landmark_anchor_nodes:
        print("\n[5.5] Re-estimating landmark positions from post-pass-2 poses...")
        for _lm_idx in sorted(_landmark_anchor_nodes):
            _lm_edges = [_e for _e in joint_pose_graph.edges if _e.target_node_id == _lm_idx]
            if not _lm_edges:
                continue
            _new_wps = []
            for _le in _lm_edges:
                _rn = _le.source_node_id
                _rp = joint_pose_graph.nodes[_rn].pose
                _T_ap = np.asarray(_le.transformation)
                _new_wps.append(_rp[:3, :3] @ _T_ap[:3, 3] + _rp[:3, 3])
            _new_mean = np.mean(_new_wps, axis=0)
            _new_T = joint_pose_graph.nodes[_lm_idx].pose.copy()
            _new_T[0, 3] = _new_mean[0]
            _new_T[2, 3] = _new_mean[2]
            joint_pose_graph.nodes[_lm_idx].pose = _new_T
            print(f"  Node {_lm_idx}: → ({_new_mean[0]:.2f},{_new_mean[2]:.2f})")
        _pass3_cfg = {**cfg, "slam": {**cfg["slam"], "gbp_joint_iterations": _extra_passes}}
        print(f"\n[5.6] Joint pose graph optimisation (pass 3, {_extra_passes} iters)...")
        joint_pose_graph = optimise_pose_graph(joint_pose_graph, _pass3_cfg, joint=True,
                                               extra_anchors=_landmark_anchor_nodes)

    # 6. TSDF integration (Joint)
    mesh = o3d.geometry.TriangleMesh()
    pcd = o3d.geometry.PointCloud()
    if not args.localization_only:
        print("\n[6] Joint dense reconstruction...")
        # This will integrate all robots into one global volume
        node_offset = 0
        for robot_idx in range(len(data_dirs)):
            print(f"  Integrating Robot {robot_idx}...")
            intrinsic = load_intrinsics(data_dirs[robot_idx], cfg)
            robot_kf_indices = all_kf_indices[robot_idx]
            
            # Sub-graph for this robot
            robot_nodes = joint_pose_graph.nodes[node_offset : node_offset + len(robot_kf_indices)]
            
            # Create a temp pose graph for this robot's integration
            temp_graph = o3d.pipelines.registration.PoseGraph()
            temp_graph.nodes = robot_nodes
            
            r_mesh, r_pcd = integrate_tsdf(all_pairs[robot_idx], robot_kf_indices, temp_graph, intrinsic, cfg)
            mesh += r_mesh
            pcd += r_pcd
            
            node_offset += len(robot_kf_indices)
    else:
        print("\n[6] Skipping joint dense reconstruction (localization-only mode)...")

    # 7. 2D occupancy grid from LiDAR (Joint)
    output_dir = args.output
    if not args.localization_only:
        print("\n[7] Joint 2D occupancy grid...")
        os.makedirs(output_dir, exist_ok=True)
        generate_occupancy_grid(all_lidar_scans, all_lidar_meta, joint_pose_graph, all_kf_timestamps, cfg, output_dir)
    else:
        print("\n[7] Skipping joint 2D occupancy grid (localization-only mode)...")
    
    # 8. Save
    print("\n[8] Saving joint results...")
    os.makedirs(output_dir, exist_ok=True)
    
    # Save trajectory for each robot individually
    node_offset = 0
    for robot_idx in range(len(data_dirs)):
        r_timestamps = all_kf_timestamps[robot_idx]
        robot_nodes = joint_pose_graph.nodes[node_offset : node_offset + len(r_timestamps)]
        temp_graph = o3d.pipelines.registration.PoseGraph()
        temp_graph.nodes = robot_nodes
        save_trajectory(temp_graph, r_timestamps, os.path.join(output_dir, f"robot{robot_idx}_trajectory.txt"))
        node_offset += len(r_timestamps)
    
    # Save the 2D trajectory plot
    plot_and_save_trajectories(joint_pose_graph, all_kf_timestamps, os.path.join(output_dir, "trajectory_plot.png"), data_dirs=data_dirs)
    
    if not args.localization_only:
        o3d.io.write_triangle_mesh(os.path.join(output_dir, "joint_reconstruction.ply"), mesh)
        o3d.io.write_point_cloud(os.path.join(output_dir, "joint_pointcloud.ply"), pcd)

    elapsed = time.time() - t0
    print(f"\n{'='*60}")
    print(f"  ✓  Multi-Robot SLAM complete in {elapsed:.1f}s")
    print(f"{'='*60}\n")

    if not args.no_vis:
        node_counts = [len(ts) for ts in all_kf_timestamps]
        visualise_results(mesh, pcd, joint_pose_graph, node_counts)


if __name__ == "__main__":
    main()
