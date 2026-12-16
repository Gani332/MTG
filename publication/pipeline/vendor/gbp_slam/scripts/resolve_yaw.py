import numpy as np

# Base frame → camera optical frame (inverse of T_opt_to_base used in pipeline)
_R_base_to_opt = np.array([
    [ 0, -1,  0],
    [ 0,  0, -1],
    [ 1,  0,  0]
], dtype=float)

_T_opt_to_base = np.array([
    [ 0,  0,  1,  0],
    [-1,  0,  0,  0],
    [ 0, -1,  0,  0],
    [ 0,  0,  0,  1]
], dtype=float)
_T_base_to_opt = np.linalg.inv(_T_opt_to_base)


def _tag_pos_cam(tag_in_base):
    """Tag position from robot base frame into camera optical frame."""
    return _R_base_to_opt @ tag_in_base[:3, 3]


def _rot_y(theta):
    """Y-axis rotation in camera optical frame (ground-plane rotation)."""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _raw_trans_cam(tag_in_base, yaw_offset):
    """Build hypothesised anchor→float transform in camera optical frame."""
    c, s = np.cos(yaw_offset), np.sin(yaw_offset)
    R_offset = np.array([[ c, 0, s], [0, 1, 0], [-s, 0, c]])
    raw = np.eye(4)
    raw[:3, :3] = tag_in_base[:3, :3] @ R_offset
    raw[:3, 3]  = tag_in_base[:3, 3]
    return _T_base_to_opt @ raw @ _T_opt_to_base


def resolve_yaw_from_odom(tag_in_base, pose_anchor, pose_floating, r1_is_anchor,
                          all_detections=None):
    """Resolve 90° yaw ambiguity using starting-position consistency.

    For each hypothesis H, estimates the floating robot's effective starting
    position from every tag detection where the anchor observed the float:

        p_start_eff = p_tag_world - _rot_y(H) @ d_float

    where p_tag_world = anchor_pose[:3,:3] @ tag_pos_cam + anchor_pose[:3,3]
    and d_float = float_pose[:3,3] (cumulative odometry displacement).

    Correct H → consistent p_start_eff across all detections (min XZ variance).
    Wrong H → scatter, because d_float gets rotated differently each time.
    Works whether the tag is at the robot centre or offset (e.g. front-mounted):
    any fixed tag offset is absorbed into p_start_eff and remains constant.

    Falls back to the legacy position-comparison method if < 3 detections given.
    """
    if all_detections is not None and len(all_detections) >= 3:
        variances = np.zeros(4)
        for h in range(4):
            R_h = _rot_y(h * np.pi / 2.0)
            p_starts = []
            for (tib, pa, pf) in all_detections:
                p_tag_cam   = _tag_pos_cam(tib)
                p_tag_world = pa[:3, :3] @ p_tag_cam + pa[:3, 3]
                d_float     = pf[:3, 3]
                p_start_xz  = (p_tag_world - R_h @ d_float)[[0, 2]]
                p_starts.append(p_start_xz)
            arr    = np.array(p_starts)
            centre = arr.mean(0)
            variances[h] = float(((arr - centre) ** 2).sum())

        best_h   = int(np.argmin(variances))
        sorted_v = np.sort(variances)
        ratio    = float(sorted_v[1] / (sorted_v[0] + 1e-9))
        ok       = ratio > 2.0

        print(f"    [Odom Disambig] Variances: {variances.round(3)}  "
              f"best={best_h * 90}° (var={variances[best_h]:.3f})  "
              f"ratio={ratio:.2f}  n={len(all_detections)} dets")
        if ok:
            print(f"    [Odom Disambig] Resolved: offset = {best_h * 90}°")
        else:
            print(f"    [Odom Disambig] Low confidence — applying best guess ({best_h * 90}°)")
        return best_h * np.pi / 2.0, ok

    # Legacy fallback — broken when tag is at robot centre (equal errors), kept
    # as safety net when fewer than 3 anchor-observes-float detections exist.
    errors = np.zeros(4)
    for h in range(4):
        T_cam = _raw_trans_cam(tag_in_base, h * np.pi / 2.0)
        if r1_is_anchor:
            ideal_float = pose_anchor @ T_cam
        else:
            ideal_float = pose_anchor @ np.linalg.inv(T_cam)
        errors[h] = np.linalg.norm(ideal_float[:3, 3] - pose_floating[:3, 3])

    best_h = int(np.argmin(errors))
    sorted_e = np.sort(errors)
    confidence_ratio = float(sorted_e[1] / (sorted_e[0] + 1e-9))
    ok = (errors[best_h] < 2.0 and confidence_ratio > 2.0)

    print(f"    [Odom Disambig] Errors(m): {errors.round(3)}  "
          f"best={best_h * 90}° (err={errors[best_h]:.3f}m)  ratio={confidence_ratio:.2f}")
    if ok:
        print(f"    [Odom Disambig] Resolved: offset = {best_h * 90}°")
    else:
        print(f"    [Odom Disambig] Low confidence — applying best guess ({best_h * 90}°)")
    return best_h * np.pi / 2.0, ok


def resolve_cube_of_chaos(r1, r2, r1_is_anchor,
                          first_tag_in_base, pose_anchor, pose_floating,
                          parsed_edges, joint_pose_graph, cfg=None):
    """Resolve 90-degree yaw ambiguity via velocity direction matching.

    For each hypothesis h in {0, 90, 180, 270} degrees, the expected apparent
    displacement of the floating robot's tag in the anchor's camera frame is:

        delta_tag_predicted = R_h @ delta_float - delta_anchor

    where delta_anchor / delta_float are robot displacements in their own
    camera optical frames, taken from consecutive joint-graph poses.
    The hypothesis whose prediction best matches the observed tag displacement
    (highest cosine similarity, summed over all valid consecutive detection pairs)
    is selected. Drift-independent because only instantaneous velocities are used.
    """
    if cfg is None:
        cfg = {}

    anchor   = r1 if r1_is_anchor else r2
    floating = r2 if r1_is_anchor else r1

    matching_edges = [e for e in parsed_edges
                      if (e['r1'] == r1 and e['r2'] == r2) or
                         (e['r1'] == r2 and e['r2'] == r1)]

    if len(matching_edges) < 2:
        return 0.0, False

    matching_edges.sort(key=lambda x: x['ts'])

    max_dt   = cfg.get('slam', {}).get('tag_constraints', {}).get('max_velocity_dt', 3.0)
    min_move = 0.05   # min floating-robot motion (m) needed to read direction
    min_conf = cfg.get('slam', {}).get('tag_constraints', {}).get('min_velocity_confidence', 0.3)

    scores  = np.zeros(4)
    n_pairs = 0

    for k in range(len(matching_edges) - 1):
        e1, e2 = matching_edges[k], matching_edges[k + 1]

        dt = e2['ts'] - e1['ts']
        if dt < 0.05 or dt > max_dt:
            continue

        # Formula is exact only when the anchor robot is the observer, because
        # then the tag displacement is directly in the anchor's camera frame.
        if e1['r1'] != anchor or e2['r1'] != anchor:
            continue

        node_anc1, node_flt1 = e1['node_i'], e1['node_j']
        node_anc2, node_flt2 = e2['node_i'], e2['node_j']

        if node_anc1 == node_anc2 and node_flt1 == node_flt2:
            continue  # same keyframe pair — no velocity info

        # Observed tag displacement in anchor's camera optical frame
        delta_tag = _tag_pos_cam(e2['tag_in_base']) - _tag_pos_cam(e1['tag_in_base'])
        if np.linalg.norm(delta_tag) < 0.01:
            continue

        # Anchor displacement in its own frame (from joint graph)
        T_a1 = joint_pose_graph.nodes[node_anc1].pose
        T_a2 = joint_pose_graph.nodes[node_anc2].pose
        delta_anc = (np.linalg.inv(T_a1) @ T_a2)[:3, 3]

        # Floating robot displacement in its own frame (from joint graph)
        T_f1 = joint_pose_graph.nodes[node_flt1].pose
        T_f2 = joint_pose_graph.nodes[node_flt2].pose
        delta_flt = (np.linalg.inv(T_f1) @ T_f2)[:3, 3]

        if np.linalg.norm(delta_flt) < min_move:
            continue  # too little motion to read direction reliably

        for n in range(4):
            predicted = _rot_y(n * np.pi / 2.0) @ delta_flt - delta_anc
            if np.linalg.norm(predicted) < 0.01:
                continue
            scores[n] += (np.dot(predicted, delta_tag) /
                          (np.linalg.norm(predicted) * np.linalg.norm(delta_tag)))
        n_pairs += 1

    if n_pairs == 0:
        print(f"    [Velocity Disambig] No anchor-observer pairs found — cannot resolve yaw")
        return 0.0, False

    best_n     = int(np.argmax(scores))
    sorted_s   = np.sort(scores)[::-1]
    confidence = float(sorted_s[0] - sorted_s[1])

    print(f"    [Velocity Disambig] Scores: {scores.round(2)}  "
          f"best={best_n * 90}°  conf={confidence:.2f}  n={n_pairs} pairs")

    if confidence < min_conf or scores[best_n] <= 0:
        print(f"    [Velocity Disambig] Low confidence — applying best guess, skipping edge wiring")
        return best_n * np.pi / 2.0, False

    print(f"    [Velocity Disambig] Resolved: offset = {best_n * 90}° (confidence: {confidence:.2f})")
    return best_n * np.pi / 2.0, True
