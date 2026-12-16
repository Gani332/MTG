import numpy as np
import open3d as o3d
import copy
import scipy.linalg

def project_to_se2(T):
    """Project a 3D transformation in camera optical frame to planar SE(2) (X-Z plane)."""
    R_xz = np.array([
        [T[0, 0], T[0, 2]],
        [T[2, 0], T[2, 2]]
    ])
    U, _, Vt = np.linalg.svd(R_xz)
    R_SO2 = U @ Vt
    if np.linalg.det(R_SO2) < 0:
        R_SO2[:, 1] *= -1

    T_proj = np.eye(4)
    T_proj[0, 0] = R_SO2[0, 0]
    T_proj[0, 2] = R_SO2[0, 1]
    T_proj[2, 0] = R_SO2[1, 0]
    T_proj[2, 2] = R_SO2[1, 1]
    T_proj[0, 3] = T[0, 3]
    T_proj[2, 3] = T[2, 3]
    T_proj[1, 3] = 0.0
    return T_proj


def vector_to_se3(v):
    """Convert 6D twist (vx, vy, vz, wx, wy, wz) to SE(3) matrix."""
    w = v[3:]
    v_trans = v[:3]

    W = np.array([
        [0,     -w[2],  w[1]],
        [w[2],   0,    -w[0]],
        [-w[1],  w[0],  0   ]
    ])

    T = np.eye(4)
    theta = np.linalg.norm(w)
    if theta < 1e-7:
        T[:3, :3] = np.eye(3) + W
        T[:3, 3] = v_trans
    else:
        T[:3, :3] = scipy.linalg.expm(W)
        T[:3, 3] = v_trans
    return T


def se3_to_vector(T):
    """Convert SE(3) matrix to 6D twist vector using Rodrigues formula (O(1))."""
    R = T[:3, :3]
    t = T[:3, 3]

    cos_theta = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    theta = np.arccos(cos_theta)
    if theta < 1e-7:
        w = np.zeros(3)
    else:
        factor = theta / (2.0 * np.sin(theta))
        w = factor * np.array([R[2, 1] - R[1, 2],
                                R[0, 2] - R[2, 0],
                                R[1, 0] - R[0, 1]])

    return np.concatenate([t, w])


def adjoint_se3(T):
    """6×6 adjoint of an SE(3) transform for the [translation; rotation] twist convention.

    Ad(T) = [[R,    skew(t)·R],
              [0,       R    ]]

    Satisfies: T · Exp(τ) · T⁻¹ = Exp(Ad(T) · τ)
    """
    R = T[:3, :3]
    t = T[:3, 3]
    t_skew = np.array([
        [ 0,    -t[2],  t[1]],
        [ t[2],  0,    -t[0]],
        [-t[1],  t[0],  0   ]
    ])
    Ad = np.zeros((6, 6))
    Ad[:3, :3] = R
    Ad[:3, 3:] = t_skew @ R
    Ad[3:, 3:] = R
    return Ad


class GBPNode:
    """Variable node in the factor graph representing a robot pose."""
    def __init__(self, node_id, initial_pose):
        self.node_id = node_id
        self.pose = initial_pose.copy()

        # Aggregated belief in information form (rebuilt from inbox each iteration)
        self.eta = np.zeros(6)
        self.Lambda = np.eye(6) * 1e-6

        # Inbox: keyed by factor_id → latest message from that factor
        self.inbox_eta = {}
        self.inbox_Lambda = {}

    def aggregate_belief(self):
        """Rebuild eta/Lambda from all inbox messages plus weak prior."""
        eta = np.zeros(6)
        Lam = np.eye(6) * 1e-6
        for f_id in self.inbox_eta:
            eta += self.inbox_eta[f_id]
            Lam += self.inbox_Lambda[f_id]
        self.eta = eta
        self.Lambda = Lam


class GBPFactor:
    """Factor node representing a relative pose measurement (edge)."""
    def __init__(self, factor_id, id_i, id_j, measurement_T, information_matrix):
        self.factor_id = factor_id
        self.id_i = id_i
        self.id_j = id_j
        self.Z = measurement_T
        self.Omega = information_matrix

        # Previous outgoing messages — needed to compute cavity beliefs
        self.msg_to_i = (np.zeros(6), np.zeros((6, 6)))
        self.msg_to_j = (np.zeros(6), np.zeros((6, 6)))

    def compute_messages(self, node_i, node_j):
        """
        Linearize the relative-pose error and compute outgoing GBP messages
        using proper SE(3) adjoint Jacobians and Schur-complement marginalization.

        Error: e = log(Z⁻¹ · Xi⁻¹ · Xj)

        Right-perturbation Jacobians (J_r ≈ I approximation):
            Ji = -Ad(Xj⁻¹ · Xi)    Jj = +I

        Joint factor information:
            H_ii = Ad^T Ω Ad,  H_jj = Ω
            H_ij = -Ad^T Ω,    H_ji = -Ω Ad
            b_i  = Ad^T Ω e,   b_j  = -Ω e

        Message to i marginalizes out j via the cavity belief at j (Schur complement):
            Λ_msg_i = H_ii - H_ij (H_jj + Λ_cav_j)⁻¹ H_ji
            η_msg_i = b_i  - H_ij (H_jj + Λ_cav_j)⁻¹ (b_j + η_cav_j)
        """
        Xi = node_i.pose
        Xj = node_j.pose

        # Error: e = log(Z^-1 * Xi^-1 * Xj)
        error_matrix = np.linalg.inv(self.Z) @ np.linalg.inv(Xi) @ Xj
        e_vec = se3_to_vector(error_matrix)

        # Cauchy robust kernel: automatically downweight factors with large residuals
        # (false loop closures). Odometry edges have e_norm << 0.05 m so they are
        # unaffected (w ≈ 1). Inter-robot loop closures with large residuals get
        # progressively downweighted: at 0.5 m → w ≈ 0.26, at 1 m → w ≈ 0.08.
        e_trans_norm = float(np.sqrt(e_vec[0]**2 + e_vec[2]**2))
        if e_trans_norm > 0.05:
            _sigma_r = 1.5
            robust_w = 1.0 / (1.0 + (e_trans_norm / _sigma_r) ** 2)
        else:
            robust_w = 1.0
        Omega = self.Omega * robust_w

        # Proper SE(3) Jacobians via adjoint of the j-to-i relative transform
        Ad = adjoint_se3(np.linalg.inv(Xj) @ Xi)  # Ad(Xj⁻¹ · Xi)

        H_ii =  Ad.T @ Omega @ Ad
        H_jj =  Omega
        H_ij = -Ad.T @ Omega
        H_ji = -Omega @ Ad
        b_i  =  Ad.T @ Omega @ e_vec
        b_j  = -Omega @ e_vec

        prev_eta_i, prev_Lam_i = self.msg_to_i
        prev_eta_j, prev_Lam_j = self.msg_to_j

        # Cavity: total node belief minus this factor's previous message
        Lam_i_cav = node_i.Lambda - prev_Lam_i
        eta_i_cav = node_i.eta    - prev_eta_i
        Lam_j_cav = node_j.Lambda - prev_Lam_j
        eta_j_cav = node_j.eta    - prev_eta_j

        # Message to i: marginalize out j
        try:
            S_j = H_jj + Lam_j_cav + np.eye(6) * 1e-3  # regularize for stability
            S_j_inv = np.linalg.inv(S_j)
            new_Lam_i = H_ii - H_ij @ S_j_inv @ H_ji
            new_eta_i = b_i  - H_ij @ S_j_inv @ (b_j + eta_j_cav)
        except np.linalg.LinAlgError:
            new_Lam_i = H_ii
            new_eta_i = b_i

        # Message to j: marginalize out i
        try:
            S_i = H_ii + Lam_i_cav + np.eye(6) * 1e-3  # regularize for stability
            S_i_inv = np.linalg.inv(S_i)
            new_Lam_j = H_jj - H_ji @ S_i_inv @ H_ij
            new_eta_j = b_j  - H_ji @ S_i_inv @ (b_i + eta_i_cav)
        except np.linalg.LinAlgError:
            new_Lam_j = H_jj
            new_eta_j = b_j

        self.msg_to_i = (new_eta_i, new_Lam_i)
        self.msg_to_j = (new_eta_j, new_Lam_j)


def optimise_pose_graph_gbp(pose_graph, num_iterations=30, damping=0.3, extra_anchors=None, **kwargs):
    """
    Gaussian Belief Propagation solver for Open3D PoseGraph.
    Uses proper Schur-complement marginalization for factor-to-variable messages.
    Damping blends each new message with the previous one to prevent oscillation
    on loopy graphs (standard fix for synchronous GBP).
    """
    print(f"\n  [GBP] Initialising Gaussian Belief Propagation with {num_iterations} iterations (damping={damping})...", flush=True)

    # Build nodes
    nodes = {}
    for i, node in enumerate(pose_graph.nodes):
        nodes[i] = GBPNode(node_id=i, initial_pose=node.pose)

    # Build factors
    factors = []
    for f_idx, edge in enumerate(pose_graph.edges):
        info_mat = np.asarray(edge.information)
        factors.append(GBPFactor(
            factor_id=f_idx,
            id_i=edge.source_node_id,
            id_j=edge.target_node_id,
            measurement_T=edge.transformation,
            information_matrix=info_mat
        ))

    print(f"  [GBP] Built Factor Graph: {len(nodes)} Variables, {len(factors)} Factors.", flush=True)

    for it in range(num_iterations):

        # Anchor node 0 to origin (strong prior; key -1 never collides with factor IDs)
        nodes[0].inbox_Lambda[-1] = np.eye(6) * 1e9
        nodes[0].inbox_eta[-1]    = np.zeros(6)

        # Anchor landmark nodes at their estimated positions (key -2, never collides)
        if extra_anchors:
            for _anc in extra_anchors:
                if _anc in nodes:
                    nodes[_anc].inbox_Lambda[-2] = np.eye(6) * 1e9
                    nodes[_anc].inbox_eta[-2]    = np.zeros(6)

        # Step A: Aggregate node beliefs from PREVIOUS iteration's messages.
        #         Factors will use these (minus their own old message) as cavity beliefs.
        for idx in nodes:
            nodes[idx].aggregate_belief()

        # Step B: All factors compute new messages simultaneously (synchronous GBP).
        #         Each uses the cavity belief = node total - this factor's old message.
        for factor in factors:
            factor.compute_messages(nodes[factor.id_i], nodes[factor.id_j])

        # Step C: Deliver new messages with damping to prevent oscillation.
        #         Blend new message with previous delivered message, then store
        #         the damped result in both the inbox and the factor (so the next
        #         iteration's cavity computation uses the same damped message).
        for factor in factors:
            eta_i_new,  Lam_i_new  = factor.msg_to_i
            eta_j_new,  Lam_j_new  = factor.msg_to_j

            eta_i_old  = nodes[factor.id_i].inbox_eta.get(factor.factor_id,  np.zeros(6))
            Lam_i_old  = nodes[factor.id_i].inbox_Lambda.get(factor.factor_id, np.zeros((6, 6)))
            eta_j_old  = nodes[factor.id_j].inbox_eta.get(factor.factor_id,  np.zeros(6))
            Lam_j_old  = nodes[factor.id_j].inbox_Lambda.get(factor.factor_id, np.zeros((6, 6)))

            eta_i_d = damping * eta_i_new + (1 - damping) * eta_i_old
            Lam_i_d = damping * Lam_i_new + (1 - damping) * Lam_i_old
            eta_j_d = damping * eta_j_new + (1 - damping) * eta_j_old
            Lam_j_d = damping * Lam_j_new + (1 - damping) * Lam_j_old

            nodes[factor.id_i].inbox_eta[factor.factor_id]    = eta_i_d
            nodes[factor.id_i].inbox_Lambda[factor.factor_id] = Lam_i_d
            nodes[factor.id_j].inbox_eta[factor.factor_id]    = eta_j_d
            nodes[factor.id_j].inbox_Lambda[factor.factor_id] = Lam_j_d

            # Keep factor's stored message in sync so cavity = total − damped_prev is correct
            factor.msg_to_i = (eta_i_d, Lam_i_d)
            factor.msg_to_j = (eta_j_d, Lam_j_d)

        # Step D: Re-aggregate, compute candidate updates, backtracking line search.
        for idx in nodes:
            nodes[idx].aggregate_belief()

        # Collect raw unclamped updates for every node
        raw_dx = {}
        for idx in nodes:
            try:
                dx = np.linalg.solve(nodes[idx].Lambda, nodes[idx].eta)
            except np.linalg.LinAlgError:
                dx = np.zeros(6)
            dx_norm = np.linalg.norm(dx)
            if dx_norm > 0.5:
                dx = (dx / dx_norm) * 0.5
            raw_dx[idx] = dx

        # Robust chi2 (Cauchy kernel, matching GBP messages) used for line search and logging.
        # The unrobust chi2 was previously used here, which caused a mismatch: GBP messages
        # are computed under the robust objective, but moves that decrease robust chi2 can
        # temporarily increase unrobust chi2 (high-info odometry penalises the intermediate
        # per-node kinks that GBP builds up before corrections propagate along the chain).
        _sigma_r = 1.5
        def _chi2(pose_dict):
            c = 0.0
            for f in factors:
                Xi = pose_dict[f.id_i]
                Xj = pose_dict[f.id_j]
                e = se3_to_vector(np.linalg.inv(f.Z) @ np.linalg.inv(Xi) @ Xj)
                e_norm = float(np.sqrt(e[0]**2 + e[2]**2))
                w = 1.0 if e_norm <= 0.05 else 1.0 / (1.0 + (e_norm / _sigma_r) ** 2)
                c += w * (e @ f.Omega @ e)
            return c

        current_poses = {idx: nodes[idx].pose for idx in nodes}
        global_chi2 = _chi2(current_poses)

        # Backtracking line search over {1, 0.5, 0.25, 0.125, 0.0625}.
        accepted_alpha = 0.0
        for alpha in (1.0, 0.5, 0.25, 0.125, 0.0625):
            candidate = {}
            for idx in nodes:
                p = nodes[idx].pose @ vector_to_se3(raw_dx[idx] * alpha)
                candidate[idx] = project_to_se2(p)
            candidate_chi2 = _chi2(candidate)
            if candidate_chi2 < global_chi2:
                accepted_alpha = alpha
                for idx in nodes:
                    nodes[idx].pose = candidate[idx]
                global_chi2 = candidate_chi2
                break

        total_dx = sum(np.linalg.norm(raw_dx[idx]) * accepted_alpha for idx in nodes)

        print(f"  [GBP] Iteration {it+1}/{num_iterations} | "
              f"Chi2: {global_chi2:.2f} | "
              f"Avg update: {total_dx/len(nodes):.5f} | "
              f"alpha: {accepted_alpha:.4f}", flush=True)

    print("  [GBP] Message passing complete.", flush=True)

    # Reconstruct optimized Open3D PoseGraph
    optimized_graph = copy.deepcopy(pose_graph)
    for i in range(len(optimized_graph.nodes)):
        optimized_graph.nodes[i].pose = nodes[i].pose

    return optimized_graph
