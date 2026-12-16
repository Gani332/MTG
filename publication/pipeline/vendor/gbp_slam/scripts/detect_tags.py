import os
import argparse
import json
import glob
import cv2
import numpy as np
from tqdm import tqdm
from scipy.spatial.transform import Rotation
from pupil_apriltags import Detector

def load_intrinsics(data_dir):
    """Load camera matrix parameters [fx, fy, cx, cy] for the detector."""
    json_path = os.path.join(data_dir, "camera_intrinsics.json")
    if not os.path.exists(json_path):
        return None
    with open(json_path) as f:
        info = json.load(f)
    return [info["fx"], info["fy"], info["cx"], info["cy"]]

def main():
    parser = argparse.ArgumentParser(description="Offline AprilTag Detector for Multi-Robot SLAM")
    parser.add_argument("--data", type=str, nargs="+", required=True, help="Extracted data directories")
    parser.add_argument("--tag-size", type=float, default=0.16, help="Physical size of the tag in meters (default: 0.16m)")
    parser.add_argument("--family", type=str, default="tag36h11", help="AprilTag family (default: tag36h11)")
    parser.add_argument("--margin", type=float, default=30.0, help="Minimum decision margin to accept a detection")
    args = parser.parse_args()

    # Initialize the high-speed detector
    print(f"Initializing detector (Family: {args.family}, Tag Size: {args.tag_size}m)...")
    try:
        detector = Detector(families=args.family)
    except ModuleNotFoundError:
        print("Error: pupil-apriltags is not installed.")
        print("Please run: pip install pupil-apriltags opencv-python scipy tqdm")
        return

    for data_dir in args.data:
        print(f"\n[{os.path.basename(data_dir)}] Scanning for AprilTags...")
        
        intrinsics = load_intrinsics(data_dir)
        if intrinsics is None:
            print("  ⚠ No camera_intrinsics.json found. Skipping this robot.")
            continue
            
        rgb_dir = os.path.join(data_dir, "rgb")
        if not os.path.exists(rgb_dir):
            print("  ⚠ No rgb/ directory found. Skipping.")
            continue
            
        image_files = sorted(glob.glob(os.path.join(rgb_dir, "*.png")) + glob.glob(os.path.join(rgb_dir, "*.jpg")))
        if not image_files:
            print("  ⚠ No images found in rgb/. Skipping.")
            continue
            
        output_file = os.path.join(data_dir, "tags.txt")
        detections_found = 0
        
        with open(output_file, "w") as f:
            f.write("# timestamp tag_id tx ty tz qx qy qz qw\n")
            
            for img_path in tqdm(image_files, desc="  Detecting", unit="img"):
                # The filename represents the exact ROS timestamp
                basename = os.path.basename(img_path)
                ts_str = os.path.splitext(basename)[0]
                try:
                    ts = float(ts_str)
                except ValueError:
                    continue
                    
                # The detector requires grayscale images
                img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
                if img is None:
                    continue
                    
                # Detect tags and estimate 6-DoF pose relative to the camera
                detections = detector.detect(img, estimate_tag_pose=True, camera_params=intrinsics, tag_size=args.tag_size)
                
                for det in detections:
                    # Filter out blurry or false-positive detections
                    if det.decision_margin < args.margin:
                        continue
                        
                    tag_id = det.tag_id
                    t = det.pose_t.flatten()  # 3D Translation [x, y, z]
                    rot_mat = det.pose_R      # 3x3 Rotation Matrix

                    # Fix pupil-apriltags bug: Sometimes it returns improper (left-handed) rotation matrices
                    # Enforce orthogonality and right-handedness via SVD
                    u, _, vh = np.linalg.svd(rot_mat)
                    rot_mat = np.dot(u, vh)
                    if np.linalg.det(rot_mat) < 0:
                        u[:, 2] *= -1
                        rot_mat = np.dot(u, vh)

                    # Camera is mounted upside-down (180° rotation around optical Z-axis).
                    # The detector returns poses in the physically inverted camera frame
                    # (X→−X, Y→−Y, Z unchanged). Convert to standard optical frame.
                    R_flip = np.diag([-1.0, -1.0, 1.0])
                    t       = R_flip @ t
                    rot_mat = R_flip @ rot_mat
                    
                    # Convert rotation matrix to quaternion [x, y, z, w] for SLAM graph
                    quat = Rotation.from_matrix(rot_mat).as_quat()
                    
                    # Log the measurement: relative transform from Camera to Tag
                    f.write(f"{ts:.6f} {tag_id} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} {quat[0]:.6f} {quat[1]:.6f} {quat[2]:.6f} {quat[3]:.6f}\n")
                    detections_found += 1
                    
        print(f"  ✓ Finished! Saved {detections_found} highly-confident tag detections to tags.txt")

if __name__ == "__main__":
    main()
