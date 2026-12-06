#!/usr/bin/env python3
"""Pure-Python M1 safety & elastic formation core (zero rospy dependency).

Combines:
  1. Distributed reference-velocity observer (only pinned UAVs see v_ref)
  2. Elastic damped consensus formation tracking (relaxes formation stiffness near obstacles)
  3. Angularly-binned local LiDAR obstacle repulsion + tangential slide + CBF velocity filter
  4. Reciprocal inter-UAV collision avoidance (min separation >= 1.5 m)
  5. Soft altitude guard + velocity clamping
"""
import math
import numpy as np


def quat_to_rot_matrix(qx, qy, qz, qw):
    """Quaternion (x, y, z, w) -> 3x3 rotation matrix."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return np.eye(3, dtype=float)
    x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=3.0, beta=4.5):
    """Update distributed reference-velocity estimates v_hat (N x 3)."""
    n = v_hat.shape[0]
    dv = np.zeros_like(v_hat)
    for i in range(n):
        for j in range(n):
            if adj[i, j] > 0.0:
                dv[i] -= alpha * adj[i, j] * (v_hat[i] - v_hat[j])
        if pinning[i] > 0.0:
            dv[i] -= beta * pinning[i] * (v_hat[i] - v_ref)
    return v_hat + dt * dv


class LocalObstacleMemory:
    """Rolling 3D world-frame obstacle memory covering tilted MID-360S rear blind zone.

    Because the Liyumen X8 MID-360S is pitched forward -22.5 deg, its rear vertical FOV
    starts at +15.5 deg (blind to horizontal trunks behind the drone within ~3m).
    Maintaining a lightweight 0.20m rolling voxel memory gives the CBF full 360-deg
    awareness when backing up, rotating, or sliding tangentially around trees.
    """

    def __init__(self, voxel_size=0.20, ttl_sec=8.0, keep_radius=6.5):
        self.voxel_size = float(voxel_size)
        self.inv_v = 1.0 / self.voxel_size
        self.ttl_sec = float(ttl_sec)
        self.keep_radius2 = float(keep_radius) ** 2
        self.voxels = {}  # (ix, iy, iz) -> last_seen_sec

    def update(self, lidar_local_xyz, pos_world, quat_world, now_sec, r_min=0.22, r_max=6.0):
        pos = np.asarray(pos_world, dtype=float)
        if lidar_local_xyz is not None and len(lidar_local_xyz) > 0:
            pts = np.asarray(lidar_local_xyz, dtype=float)
            if pts.ndim == 2 and pts.shape[1] >= 3:
                r2 = pts[:, 0] ** 2 + pts[:, 1] ** 2 + pts[:, 2] ** 2
                m = (r2 >= r_min * r_min) & (r2 <= r_max * r_max) & np.isfinite(pts[:, :3]).all(axis=1)
                pts = pts[m, :3]
                if pts.shape[0] > 0:
                    rot = quat_to_rot_matrix(*quat_world)
                    w = pts @ rot.T + pos
                    idx = np.floor(w * self.inv_v).astype(np.int32)
                    uniq = np.unique(idx, axis=0)
                    vmap = self.voxels
                    t_now = float(now_sec)
                    for ix, iy, iz in uniq.tolist():
                        vmap[(ix, iy, iz)] = t_now

        # Prune expired or distant voxels
        t_cut = float(now_sec) - self.ttl_sec
        px, py = float(pos[0]), float(pos[1])
        vsz = self.voxel_size
        r2_keep = self.keep_radius2
        stale = [
            k for k, ts in self.voxels.items()
            if ts < t_cut or ((k[0] + 0.5) * vsz - px) ** 2 + ((k[1] + 0.5) * vsz - py) ** 2 > r2_keep
        ]
        for k in stale:
            del self.voxels[k]

    def get_local_points(self, pos_world, quat_world, max_dist=3.2):
        """Return remembered obstacle voxel centers in CURRENT drone body FLU frame."""
        if not self.voxels:
            return np.zeros((0, 3), dtype=float)
        pos = np.asarray(pos_world, dtype=float)
        keys = np.array(list(self.voxels.keys()), dtype=float)
        w = (keys + 0.5) * self.voxel_size
        rel = w - pos
        d2 = rel[:, 0] ** 2 + rel[:, 1] ** 2 + rel[:, 2] ** 2
        m = d2 <= float(max_dist) ** 2
        if not np.any(m):
            return np.zeros((0, 3), dtype=float)
        rot = quat_to_rot_matrix(*quat_world)
        return rel[m] @ rot  # world rel -> body FLU

    def best_escape_direction(self, pos_world, z_band=0.95, r_check=3.5, n_dirs=36, prefer_dir=None):
        """Return 2D unit vector (NWU XY) pointing toward a genuinely open corridor.

        If prefer_dir is provided, softly breaks ties ONLY among genuinely clear corridors
        (never blends an open vector into a solid obstacle/hillside wall!).
        """
        if not self.voxels:
            return np.array([1.0, 0.0], dtype=float)
        pos = np.asarray(pos_world, dtype=float)
        keys = np.array(list(self.voxels.keys()), dtype=float)
        rel = (keys + 0.5) * self.voxel_size - pos
        m = np.abs(rel[:, 2]) <= z_band
        rel = rel[m]
        if len(rel) == 0:
            return np.array([1.0, 0.0], dtype=float)
        dxy = np.hypot(rel[:, 0], rel[:, 1])
        ang = np.arctan2(rel[:, 1], rel[:, 0])
        sec_clear = np.full(n_dirs, float(r_check), dtype=float)
        sec_idx = np.clip(np.floor((ang + math.pi) / (2.0 * math.pi) * n_dirs).astype(int), 0, n_dirs - 1)
        for s in range(n_dirs):
            in_s = dxy[sec_idx == s]
            if in_s.size > 0:
                sec_clear[s] = min(float(r_check), float(np.min(in_s)))
        # Smooth with +/-1 neighbor window so we pick a genuinely wide corridor, not a 10-deg crack
        smooth = np.array(
            [min(sec_clear[(s - 1) % n_dirs], sec_clear[s], sec_clear[(s + 1) % n_dirs]) for s in range(n_dirs)],
            dtype=float,
        )
        if prefer_dir is not None:
            p = np.asarray(prefer_dir, dtype=float)
            pn = float(np.linalg.norm(p))
            if pn > 1e-6:
                p = p / pn
                # Add tiny tie-breaker ONLY to sectors with >= 1.8m clearance so we never steer into a wall
                scores = smooth.copy()
                for s in range(n_dirs):
                    if smooth[s] >= 1.8:
                        a = -math.pi + (s + 0.5) * (2.0 * math.pi / n_dirs)
                        scores[s] += 0.45 * (math.cos(a) * p[0] + math.sin(a) * p[1])
                best_s = int(np.argmax(scores))
            else:
                best_s = int(np.argmax(smooth))
        else:
            best_s = int(np.argmax(smooth))
        best_ang = -math.pi + (best_s + 0.5) * (2.0 * math.pi / n_dirs)
        return np.array([math.cos(best_ang), math.sin(best_ang)], dtype=float)


def extract_sector_obstacles(
    lidar_local_xyz,
    pos_world,
    quat_world,
    r_min=0.45,
    r_influence=2.5,
    z_band=0.85,
    n_sectors=18,
):
    """Convert local FLU LiDAR points to closest obstacle point per horizontal angular sector.

    Angular binning prevents dense nearby trunk scans (hundreds of points) from drowning out
    thinner obstacles on another side.

    Returns:
      sector_vecs_xy: list of (dist, unit_vec_from_obs_to_uav_2d, obs_world_xyz)
      min_dist: float (inf if no obstacle within r_influence)
      nearest_pt: ndarray(3,) or None
    """
    if lidar_local_xyz is None or len(lidar_local_xyz) == 0:
        return [], float("inf"), None

    pts = np.asarray(lidar_local_xyz, dtype=float)
    if pts.ndim != 2 or pts.shape[1] < 3:
        return [], float("inf"), None

    # Pre-filter in local range before matrix multiply for speed
    r2_local = pts[:, 0] ** 2 + pts[:, 1] ** 2 + pts[:, 2] ** 2
    mask = (r2_local >= r_min * r_min) & (r2_local <= (r_influence + 0.6) ** 2)
    pts = pts[mask, :3]
    if pts.shape[0] == 0:
        return [], float("inf"), None

    rot = quat_to_rot_matrix(*quat_world)
    rel_world = pts @ rot.T  # vectors from drone to obstacle in global NWU

    # Horizontal obstacle band around current flight altitude (ignores ground & high canopy)
    horiz_mask = np.abs(rel_world[:, 2]) <= z_band
    rel_world = rel_world[horiz_mask]
    if rel_world.shape[0] == 0:
        return [], float("inf"), None

    dists_xy = np.hypot(rel_world[:, 0], rel_world[:, 1])
    range_mask = (dists_xy >= r_min) & (dists_xy <= r_influence)
    rel_world = rel_world[range_mask]
    dists_xy = dists_xy[range_mask]
    if rel_world.shape[0] == 0:
        return [], float("inf"), None

    angles = np.arctan2(rel_world[:, 1], rel_world[:, 0])  # [-pi, pi]
    sector_idx = np.floor((angles + math.pi) / (2.0 * math.pi) * n_sectors).astype(int)
    sector_idx = np.clip(sector_idx, 0, n_sectors - 1)

    sector_map = {}
    min_dist = float("inf")
    nearest_pt = None

    for s in np.unique(sector_idx):
        in_s = np.where(sector_idx == s)[0]
        best_local = in_s[int(np.argmin(dists_xy[in_s]))]
        d = float(dists_xy[best_local])
        vec_uav_to_obs = rel_world[best_local]
        nx = -vec_uav_to_obs[0] / max(d, 1e-6)
        ny = -vec_uav_to_obs[1] / max(d, 1e-6)
        obs_world = pos_world + vec_uav_to_obs
        sector_map[int(s)] = (d, np.array([nx, ny], dtype=float), obs_world)
        if d < min_dist:
            min_dist = d
            nearest_pt = obs_world

    # Keep only angular local-minimum sectors (one closest surface point per distinct trunk,
    # eliminating multi-sector flank wedge-lock when gliding tangentially around a cylinder).
    sectors = []
    for s, item in sector_map.items():
        d_s = item[0]
        d_prev = sector_map[(s - 1) % n_sectors][0] if ((s - 1) % n_sectors) in sector_map else float("inf")
        d_next = sector_map[(s + 1) % n_sectors][0] if ((s + 1) % n_sectors) in sector_map else float("inf")
        if d_s <= d_prev + 1e-4 and d_s <= d_next + 1e-4:
            sectors.append(item)

    return sectors, min_dist, nearest_pt


def compute_safe_formation_cmd(
    positions,
    velocities,
    quats,
    lidar_list,
    v_hat,
    offsets,
    adj,
    pinning,
    ref_pos,
    k_c=0.65,
    k_p=1.0,
    k_d=0.15,
    v_max=1.5,
    r_obs_safe=0.75,
    r_obs_influence=1.90,
    k_obs_rep=1.3,
    k_obs_tan=0.95,
    gamma_obs=1.8,
    r_uav_safe=1.55,
    r_uav_influence=2.40,
    k_uav_rep=1.5,
    gamma_uav=1.6,
    z_min=None,
    z_max=None,
    z_band=0.85,
    r_lidar_min=0.45,
):
    """Compute collision-free elastic formation velocity commands for all N drones.

    Returns:
      cmd_vels: ndarray (N, 3) safe velocity commands in world NWU
      info: dict with:
        - avoid_vecs: ndarray (N, 3) total avoidance correction per UAV (for RViz arrows)
        - nearest_obs_pts: list of ndarray(3,) or None per UAV
        - min_obs_dist: float across all UAVs
        - min_uav_dist: float across all pairs
        - elastic_weights: list of float in [0.15, 1.0] per UAV
    """
    n = len(positions)
    cmd_vels = np.zeros((n, 3), dtype=float)
    avoid_vecs = np.zeros((n, 3), dtype=float)
    nearest_obs_pts = [None] * n
    elastic_weights = [1.0] * n
    min_obs_dist = float("inf")
    min_uav_dist = float("inf")

    # 1. Extract angularly binned obstacles for each drone
    all_sectors = []
    obs_dists = []
    for i in range(n):
        sectors, d_min, pt = extract_sector_obstacles(
            lidar_list[i] if lidar_list is not None else None,
            positions[i],
            quats[i],
            r_min=r_lidar_min,
            r_influence=r_obs_influence,
            z_band=z_band,
        )
        all_sectors.append(sectors)
        obs_dists.append(d_min)
        nearest_obs_pts[i] = pt
        if d_min < min_obs_dist:
            min_obs_dist = d_min

        # Elastic formation weight: smoothly relax formation stiffness when close to a trunk
        if d_min < r_obs_influence:
            alpha_f = (d_min - r_obs_safe) / max(r_obs_influence - r_obs_safe, 1e-3)
            elastic_weights[i] = float(np.clip(alpha_f, 0.15, 1.0))

    # 2. Nominal damped formation tracking velocity (with elastic relaxation)
    u_nom = np.zeros((n, 3), dtype=float)
    for i in range(n):
        w_f = elastic_weights[i]
        u = v_hat[i].copy()
        ei = positions[i] - offsets[i]
        for j in range(n):
            if adj[i, j] > 0.0:
                ej = positions[j] - offsets[j]
                u -= (k_c * w_f) * adj[i, j] * (ei - ej)
                u -= k_d * adj[i, j] * (velocities[i] - velocities[j])
        if pinning[i] > 0.0:
            u -= k_p * pinning[i] * (ei - ref_pos)
        # Keep altitude stiff even while flexing horizontally around trunks
        if pinning[i] <= 0.0:
            z_couple = 0.0
            for j in range(n):
                if adj[i, j] > 0.0:
                    z_couple -= k_c * (1.0 - w_f) * adj[i, j] * (ei[2] - (positions[j][2] - offsets[j][2]))
            u[2] += z_couple
        # Clamp nominal velocity BEFORE avoidance so distant ref lag never drowns out obstacle deflection
        u_norm = float(np.linalg.norm(u))
        if u_norm > v_max:
            u = u * (v_max / u_norm)
        u_nom[i] = u

    # 3. Obstacle repulsion + coherent side-locked tangential slide + CBF velocity projection
    for i in range(n):
        u_safe = u_nom[i].copy()
        sectors = all_sectors[i]
        if sectors:
            weighted_normal = np.zeros(2, dtype=float)
            w_sum = 0.0
            max_w = 0.0
            nom_xy = u_nom[i, :2]
            nom_norm = float(np.linalg.norm(nom_xy))

            for d, n_away, _pt in sectors:
                # Smooth proximity weight (0 at r_obs_influence, 1 at r_obs_safe)
                w = max(0.0, (r_obs_influence - d) / max(r_obs_influence - r_obs_safe, 0.2))
                w2 = w * w
                weighted_normal += w2 * n_away
                w_sum += w2
                if w > max_w:
                    max_w = w

            wn_norm = float(np.linalg.norm(weighted_normal))
            if wn_norm > 1e-6:
                n_net = weighted_normal / wn_norm
                # Normalized repulsion (independent of how many angular sectors a wide trunk spans)
                rep_xy = (k_obs_rep * 0.55 * max_w * max_w) * n_net

                # Side-locked tangential slide: if already slightly left of trunk relative to travel,
                # keep sliding left until past (eliminates APF saddle-point left/right chattering!)
                t_left = np.array([-n_net[1], n_net[0]], dtype=float)
                t_right = -t_left
                if nom_norm > 0.05:
                    d_hat = nom_xy / nom_norm
                    p_left = np.array([-d_hat[1], d_hat[0]], dtype=float)
                    # Lateral offset of UAV relative to obstacle along travel-left axis
                    lat_side = float(np.dot(n_net, p_left))
                    if lat_side > 0.05:
                        want_left = True
                    elif lat_side < -0.05:
                        want_left = False
                    else:
                        want_left = (i % 2 == 0)
                    # Pick whichever tangent (t_left or t_right) has positive forward progress & matches side
                    t_dir = t_left if float(np.dot(t_left, p_left)) * (1.0 if want_left else -1.0) >= 0.0 else t_right
                    # Ensure tangent never pushes backward opposite to travel
                    if float(np.dot(t_dir, d_hat)) < -0.25:
                        t_dir = t_left if float(np.dot(t_left, d_hat)) >= float(np.dot(t_right, d_hat)) else t_right
                else:
                    t_dir = t_left if (i % 2 == 0) else t_right

                into_obs = max(0.0, -float(np.dot(nom_xy, n_net)))
                # Redirect blocked forward momentum smoothly around the trunk
                tan_mag = k_obs_tan * min(max_w, 1.3) * (0.55 + 1.35 * into_obs)
                tan_xy = tan_mag * t_dir
                u_safe[:2] += rep_xy + tan_xy

            # Hard CBF safety projection against each active obstacle sector
            # Require v . n_away >= -gamma_obs * (d - r_obs_safe)
            for _ in range(3):
                for d, n_away, _pt in sectors:
                    v_away = float(np.dot(u_safe[:2], n_away))
                    min_allowed = -gamma_obs * (d - r_obs_safe)
                    if v_away < min_allowed:
                        u_safe[:2] += (min_allowed - v_away) * n_away

        # 4. Inter-UAV collision avoidance (reciprocal repulsion + CBF)
        for j in range(n):
            if i == j:
                continue
            diff = positions[i] - positions[j]
            d_ij = float(np.linalg.norm(diff))
            if d_ij < min_uav_dist:
                min_uav_dist = d_ij
            if d_ij < r_uav_influence and d_ij > 1e-4:
                n_ij = diff / d_ij
                # Smooth repulsion
                prox = (r_uav_influence - d_ij) / max(r_uav_influence - r_uav_safe, 0.2)
                u_safe += k_uav_rep * (prox * prox) * n_ij
                # Reciprocal CBF on relative velocity (each UAV handles half)
                v_rel_away = float(np.dot(u_safe - velocities[j], n_ij))
                min_rel = -gamma_uav * (d_ij - r_uav_safe)
                if v_rel_away < min_rel:
                    u_safe += 0.65 * (min_rel - v_rel_away) * n_ij

        # 5. Soft altitude safety guard (supports dynamic terrain-following z_min/z_max or scalar)
        z_lo = z_min[i] if isinstance(z_min, (list, tuple, np.ndarray)) else z_min
        z_hi = z_max[i] if isinstance(z_max, (list, tuple, np.ndarray)) else z_max
        if z_lo is not None and positions[i, 2] < z_lo and u_safe[2] < 0.0:
            u_safe[2] = max(u_safe[2], 0.8 * (z_lo - positions[i, 2]))
        elif z_hi is not None and positions[i, 2] > z_hi and u_safe[2] > 0.0:
            u_safe[2] = min(u_safe[2], -0.8 * (positions[i, 2] - z_hi))

        # 6. Speed clamp
        speed = float(np.linalg.norm(u_safe))
        if speed > v_max:
            u_safe = u_safe * (v_max / speed)

        cmd_vels[i] = u_safe
        avoid_vecs[i] = u_safe - u_nom[i]

    info = {
        "avoid_vecs": avoid_vecs,
        "nearest_obs_pts": nearest_obs_pts,
        "min_obs_dist": min_obs_dist,
        "min_uav_dist": min_uav_dist,
        "elastic_weights": elastic_weights,
    }
    return cmd_vels, info


def formation_metrics(positions, offsets, ref_pos):
    """Return (max_tracking_err, max_shape_err, min_inter_uav_dist)."""
    n = len(positions)
    track_errs = [float(np.linalg.norm((positions[i] - offsets[i]) - ref_pos)) for i in range(n)]
    shape_errs = []
    min_dist = float("inf")
    for i in range(n):
        for j in range(i + 1, n):
            actual_rel = positions[i] - positions[j]
            des_rel = offsets[i] - offsets[j]
            shape_errs.append(float(np.linalg.norm(actual_rel - des_rel)))
            min_dist = min(min_dist, float(np.linalg.norm(actual_rel)))
    return max(track_errs), max(shape_errs), min_dist


def build_fullmap_patrol_waypoints(
    x_min=-80.0,
    x_max=50.0,
    y_min=-35.0,
    y_max=80.0,
    lane_step=18.0,
    start_xy=(0.0, 0.0),
    return_home=True,
):
    """Generate a smooth boustrophedon (snake) 2D waypoint list covering [x_min,x_max] x [y_min,y_max].

    Starts at start_xy, sweeps back-and-forth along X across evenly spaced Y lanes,
    and optionally returns to start_xy.
    """
    step = max(float(lane_step), 4.0)
    span_y = max(float(y_max) - float(y_min), 0.0)
    n_lanes = max(2, int(math.ceil(span_y / step)) + 1)
    ys = np.linspace(float(y_min), float(y_max), n_lanes)

    # Start from whichever end of Y is closer to start_xy[1]
    if abs(float(start_xy[1]) - ys[-1]) < abs(float(start_xy[1]) - ys[0]):
        ys = ys[::-1]

    # Start each first lane from whichever X end is closer to start_xy[0]
    go_pos_x = abs(float(start_xy[0]) - float(x_min)) <= abs(float(start_xy[0]) - float(x_max))

    wps = [(float(start_xy[0]), float(start_xy[1]))]
    for y in ys:
        x_start = float(x_min) if go_pos_x else float(x_max)
        x_end = float(x_max) if go_pos_x else float(x_min)
        wps.append((x_start, float(y)))
        wps.append((x_end, float(y)))
        go_pos_x = not go_pos_x

    if return_home:
        wps.append((float(start_xy[0]), float(start_xy[1])))

    # Remove consecutive zero-length duplicate points
    clean = [wps[0]]
    for pt in wps[1:]:
        if math.hypot(pt[0] - clean[-1][0], pt[1] - clean[-1][1]) > 0.2:
            clean.append(pt)
    return clean


def sample_polyline_reference(waypoints_xy, elapsed, speed, t_form=8.0, t_hold=6.0):
    """Sample position & velocity along a 2D waypoint polyline.

    Returns:
      (phase_str, ref_xy ndarray(2,), v_ref_xy ndarray(2,), progress_0_1, remaining_sec, done)
    """
    spd = max(float(speed), 0.2)
    seg_lens = []
    for i in range(len(waypoints_xy) - 1):
        a = waypoints_xy[i]
        b = waypoints_xy[i + 1]
        seg_lens.append(math.hypot(b[0] - a[0], b[1] - a[1]))
    total_len = sum(seg_lens)
    t_move = total_len / spd if total_len > 1e-6 else 0.0
    t_total = t_form + t_move + t_hold

    if elapsed >= t_total:
        end = waypoints_xy[-1]
        return "DONE", np.array([end[0], end[1]], dtype=float), np.zeros(2, dtype=float), 1.0, 0.0, True

    if elapsed < t_form:
        st = waypoints_xy[0]
        return "FORM", np.array([st[0], st[1]], dtype=float), np.zeros(2, dtype=float), 0.0, t_total - elapsed, False

    t_in_move = elapsed - t_form
    if t_in_move >= t_move:
        end = waypoints_xy[-1]
        return (
            "HOLD",
            np.array([end[0], end[1]], dtype=float),
            np.zeros(2, dtype=float),
            1.0,
            max(0.0, t_total - elapsed),
            False,
        )

    dist_along = t_in_move * spd
    acc = 0.0
    for idx, slen in enumerate(seg_lens):
        if acc + slen >= dist_along or idx == len(seg_lens) - 1:
            a = np.array(waypoints_xy[idx], dtype=float)
            b = np.array(waypoints_xy[idx + 1], dtype=float)
            frac = (dist_along - acc) / max(slen, 1e-6)
            frac = float(np.clip(frac, 0.0, 1.0))
            pos = a + frac * (b - a)
            vel = (b - a) / max(slen, 1e-6) * spd
            prog = dist_along / max(total_len, 1e-6)
            return f"SEG{idx+1:02d}/{len(seg_lens):02d}", pos, vel, prog, max(0.0, t_total - elapsed), False
        acc += slen

    end = waypoints_xy[-1]
    return "HOLD", np.array([end[0], end[1]], dtype=float), np.zeros(2, dtype=float), 1.0, 0.0, False


def estimate_local_ground_from_lidars(
    positions,
    quats,
    lidar_list,
    prev_ground_z,
    dt=1.0 / 15.0,
    max_xy=8.5,
    max_climb_rate=0.85,
    alpha_lpf=0.25,
):
    """Estimate smooth local terrain elevation under the 3-UAV swarm from live LiDAR scans.

    Prevents crashing into sloped hillsides on 30-60m mountain forest maps while remaining
    immune to single underground outliers and hanging tree canopy points.
    """
    ground_zs = []
    for i in range(len(positions)):
        pts = lidar_list[i] if lidar_list is not None else None
        if pts is None or len(pts) == 0:
            continue
        p = np.asarray(pts, dtype=float)
        if p.ndim != 2 or p.shape[1] < 3:
            continue
        r2 = p[:, 0] ** 2 + p[:, 1] ** 2
        m = (r2 >= 1.0) & (r2 <= max_xy * max_xy)
        p = p[m, :3]
        if p.shape[0] < 10:
            continue
        rot = quat_to_rot_matrix(*quats[i])
        w = p @ rot.T + positions[i]
        # Candidate ground points must lie meaningfully below the drone
        below = w[w[:, 2] < positions[i, 2] - 0.8, 2]
        if below.size >= 8:
            ground_zs.append(float(np.percentile(below, 35.0)))

    if not ground_zs:
        return float(prev_ground_z)

    measured = float(np.median(ground_zs))
    # Reject wild jump (>6m in one frame)
    if abs(measured - prev_ground_z) > 6.0:
        return float(prev_ground_z)

    filtered = (1.0 - alpha_lpf) * float(prev_ground_z) + alpha_lpf * measured
    max_step = max_climb_rate * max(dt, 0.01)
    delta = float(np.clip(filtered - prev_ground_z, -max_step, max_step))
    return float(prev_ground_z) + delta


def estimate_per_uav_ground(
    positions,
    quats,
    lidar_list,
    prev_grounds,
    dt=1.0 / 15.0,
    min_xy=1.2,
    near_xy=6.5,
    max_xy=16.5,
    max_climb_rate=0.65,
    max_descent_rate=0.95,
    alpha_lpf=0.25,
    global_ground_hints=None,
):
    """Estimate smooth, anti-ratchet local ground elevation independently for each UAV.

    Uses a strict below-belly filter (z < uav_z - 1.05m) + 2-ring extraction:
      1) Near ring r in [1.2, 6.5]m (accurate on steep slopes under symmetric -52..+52 deg FOV,
         while rejecting 100% of shallow trunk returns under narrow -7 deg FOV!)
      2) Outer ring r in [6.5, 16.5]m fallback ONLY if near ring has <12 floor returns
    And anchors against the multi-view fused global ground grid when available so GAP-0001 (-7 deg)
    or dense foliage can NEVER cause a positive-feedback altitude climb ratchet!
    """
    n = len(positions)
    out = [float(prev_grounds[i]) for i in range(n)]
    for i in range(n):
        hint = None
        if global_ground_hints is not None and i < len(global_ground_hints):
            h = global_ground_hints[i]
            if h is not None and math.isfinite(float(h)):
                hint = float(h)

        meas_local = None
        pts = lidar_list[i] if lidar_list is not None else None
        if pts is not None and len(pts) > 0:
            p = np.asarray(pts, dtype=float)
            if p.ndim == 2 and p.shape[1] >= 3:
                r2 = p[:, 0] ** 2 + p[:, 1] ** 2
                m_all = (r2 >= min_xy * min_xy) & (r2 <= max_xy * max_xy)
                p = p[m_all, :3]
                r2_f = r2[m_all]
                if p.shape[0] >= 12:
                    rot = quat_to_rot_matrix(*quats[i])
                    w = p @ rot.T + positions[i]
                    # Strictly > 1.05m below the drone: rejects shallow trunk hits while keeping true floor
                    below_mask = w[:, 2] < positions[i, 2] - 1.05
                    near_below = w[below_mask & (r2_f <= near_xy * near_xy), 2]
                    if near_below.size >= 12:
                        cand = float(np.percentile(near_below, 15.0))
                        if abs(cand - out[i]) <= 4.5:
                            meas_local = cand
                    else:
                        far_below = w[below_mask, 2]
                        if far_below.size >= 12:
                            cand = float(np.percentile(far_below, 15.0))
                            near_floor = int(np.count_nonzero((far_below >= cand - 0.30) & (far_below <= cand + 0.45)))
                            if (cand <= out[i] + 0.30 or near_floor >= 12) and abs(cand - out[i]) <= 4.5:
                                meas_local = cand

        # Combine local LiDAR floor with fused global terrain grid (global map wins against upward drift!)
        if hint is not None and meas_local is not None:
            meas = min(meas_local, hint + 0.35)
            meas = 0.65 * hint + 0.35 * meas
        elif hint is not None:
            meas = hint
        elif meas_local is not None:
            meas = meas_local
        else:
            continue

        filt = (1.0 - alpha_lpf) * out[i] + alpha_lpf * meas
        max_up = max_climb_rate * max(dt, 0.01)
        max_dn = max_descent_rate * max(dt, 0.01)
        out[i] = out[i] + float(np.clip(filt - out[i], -max_dn, max_up))
    return out


def compute_independent_safe_cmd(
    positions,
    velocities,
    quats,
    lidar_list,
    goals,
    k_goal=0.95,
    v_max=1.6,
    r_obs_safe=0.85,
    r_obs_influence=2.10,
    k_obs_rep=1.35,
    k_obs_tan=0.95,
    gamma_obs=1.8,
    r_uav_safe=1.65,
    r_uav_influence=3.20,
    k_uav_rep=1.75,
    gamma_uav=1.8,
    z_min=None,
    z_max=None,
    z_band=0.85,
    r_lidar_min=0.35,
    tan_signs=None,
):
    """Independent per-UAV under-canopy safe waypoint navigation (for cooperative forest inspection).

    Each UAV tracks its own assigned tree-sector viewpoint or exploration frontier while
    maintaining hard local-min LiDAR CBF trunk avoidance and reciprocal inter-UAV separation.
    """
    n = len(positions)
    cmd_vels = np.zeros((n, 3), dtype=float)
    avoid_vecs = np.zeros((n, 3), dtype=float)
    nearest_obs_pts = [None] * n
    obs_dists = [float("inf")] * n
    min_uav_dist = float("inf")
    per_uav_min_pair = [float("inf")] * n

    for i in range(n):
        diff_g = np.asarray(goals[i], dtype=float) - positions[i]
        u_nom = k_goal * diff_g
        u_norm = float(np.linalg.norm(u_nom))
        if u_norm > v_max:
            u_nom = u_nom * (v_max / u_norm)

        u_safe = u_nom.copy()
        sectors, d_min, pt = extract_sector_obstacles(
            lidar_list[i] if lidar_list is not None else None,
            positions[i],
            quats[i],
            r_min=r_lidar_min,
            r_influence=r_obs_influence,
            z_band=z_band,
        )
        obs_dists[i] = d_min
        nearest_obs_pts[i] = pt

        # Clearance-coupled speed scheduling: smoothly slow down in tighter corridors so
        # braking distance shrinks and the drone never overshoots into danger!
        if math.isfinite(d_min) and d_min < r_obs_influence:
            clr_frac = float(np.clip((d_min - r_obs_safe) / max(r_obs_influence - r_obs_safe, 0.25), 0.0, 1.0))
            v_lim_local = v_max * (0.42 + 0.58 * clr_frac)
            u_xy_n = float(np.linalg.norm(u_nom[:2]))
            if u_xy_n > v_lim_local:
                u_nom[:2] = u_nom[:2] * (v_lim_local / u_xy_n)
                u_safe[:2] = u_nom[:2].copy()

        if sectors:
            weighted_normal = np.zeros(2, dtype=float)
            max_w = 0.0
            nom_xy = u_nom[:2]
            nom_norm = float(np.linalg.norm(nom_xy))
            for d, n_away, _pt in sectors:
                w = max(0.0, (r_obs_influence - d) / max(r_obs_influence - r_obs_safe, 0.2))
                weighted_normal += (w * w) * n_away
                if w > max_w:
                    max_w = w

            wn_norm = float(np.linalg.norm(weighted_normal))
            if wn_norm > 1e-6:
                n_net = weighted_normal / wn_norm
                rep_xy = (k_obs_rep * 0.55 * max_w * max_w) * n_net

                t_left = np.array([-n_net[1], n_net[0]], dtype=float)
                t_right = -t_left
                locked_sign = int(tan_signs[i]) if (tan_signs is not None and i < len(tan_signs)) else 0
                if nom_norm > 0.05:
                    d_hat = nom_xy / nom_norm
                    p_left = np.array([-d_hat[1], d_hat[0]], dtype=float)
                    lat_side = float(np.dot(n_net, p_left))
                    # Sticky passing-side hysteresis: prevents 15 Hz left<->right oscillation in front of trunks!
                    if locked_sign > 0 and lat_side > -0.55:
                        want_left = True
                    elif locked_sign < 0 and lat_side < 0.55:
                        want_left = False
                    elif lat_side > 0.08:
                        want_left = True
                    elif lat_side < -0.08:
                        want_left = False
                    else:
                        want_left = (i % 2 == 0)
                    t_dir = t_left if float(np.dot(t_left, p_left)) * (1.0 if want_left else -1.0) >= 0.0 else t_right
                    if locked_sign == 0 and float(np.dot(t_dir, d_hat)) < -0.25:
                        t_dir = t_left if float(np.dot(t_left, d_hat)) >= float(np.dot(t_right, d_hat)) else t_right
                    if tan_signs is not None and i < len(tan_signs):
                        tan_signs[i] = 1 if want_left else -1
                else:
                    want_left = (locked_sign > 0) if locked_sign != 0 else (i % 2 == 0)
                    t_dir = t_left if want_left else t_right

                into_obs = max(0.0, -float(np.dot(nom_xy, n_net)))
                tan_mag = k_obs_tan * min(max_w, 1.3) * (0.55 + 1.35 * into_obs)
                u_safe[:2] += rep_xy + tan_mag * t_dir

            for _ in range(3):
                for d, n_away, _pt in sectors:
                    v_away = float(np.dot(u_safe[:2], n_away))
                    min_allowed = -gamma_obs * (d - r_obs_safe)
                    if v_away < min_allowed:
                        u_safe[:2] += (min_allowed - v_away) * n_away
        elif tan_signs is not None and i < len(tan_signs):
            tan_signs[i] = 0

        # Inter-UAV collision avoidance (horizontal XY separation + right-hand passing so UAVs
        # NEVER push each other vertically into the ground or up into the pine canopy!)
        uav_neighbors = []
        for j in range(n):
            if i == j:
                continue
            diff_3d = positions[i] - positions[j]
            d_ij = float(np.linalg.norm(diff_3d))
            min_uav_dist = min(min_uav_dist, d_ij)
            per_uav_min_pair[i] = min(per_uav_min_pair[i], d_ij)
            diff_xy = diff_3d[:2]
            d_xy = float(np.linalg.norm(diff_xy))
            if d_xy < r_uav_influence and d_xy > 1e-4:
                n_xy = diff_xy / d_xy
                prox = (r_uav_influence - d_xy) / max(r_uav_influence - r_uav_safe, 0.2)
                # Right-hand tangential passing breaks head-on symmetry cleanly
                t_right = np.array([n_xy[1], -n_xy[0]], dtype=float)
                u_safe[:2] += k_uav_rep * (prox * prox) * n_xy + 0.55 * prox * t_right
                uav_neighbors.append((d_xy, n_xy, velocities[j, :2]))

        # Alternating projection: satisfy BOTH inter-UAV CBF and immovable static trunk CBF
        for _ in range(3):
            for d_xy, n_xy, vj_xy in uav_neighbors:
                v_rel_away = float(np.dot(u_safe[:2] - vj_xy, n_xy))
                min_rel = -gamma_uav * (d_xy - r_uav_safe)
                if v_rel_away < min_rel:
                    u_safe[:2] += 0.75 * (min_rel - v_rel_away) * n_xy
            if sectors:
                for d, n_away, _pt in sectors:
                    v_away = float(np.dot(u_safe[:2], n_away))
                    min_allowed = -gamma_obs * (d - r_obs_safe)
                    if v_away < min_allowed:
                        u_safe[:2] += (min_allowed - v_away) * n_away

        # Strict under-canopy Z-CBF altitude barrier + overhead branch push-down + uphill terrain floor lift!
        pts_i = lidar_list[i] if lidar_list is not None else None
        if pts_i is not None and len(pts_i) > 0:
            p_arr = np.asarray(pts_i, dtype=float)
            if p_arr.ndim == 2 and p_arr.shape[1] >= 3:
                rot_i = quat_to_rot_matrix(*quats[i])
                rel_w = p_arr[:, :3] @ rot_i.T
                dxy_c = np.hypot(rel_w[:, 0], rel_w[:, 1])
                # 1) Belly / uphill slope floor protection (dxy <= 1.15m, z in [-1.05, -0.05]m):
                #    if steep hillside rises close under belly, lift UP immediately before skids snag!
                below = rel_w[(dxy_c <= 1.15) & (rel_w[:, 2] <= -0.05) & (rel_w[:, 2] >= -1.05), 2]
                if below.size >= 3:
                    # 80th percentile resists single stray twig while catching real rising ground sheet
                    floor_rel_z = float(np.percentile(below, 80.0))
                    clearance_below = -floor_rel_z  # positive meters below drone
                    if clearance_below < 0.95:
                        min_vz_floor = 1.4 * (0.95 - clearance_below)
                        if u_safe[2] < min_vz_floor:
                            u_safe[2] = min_vz_floor
                # 2) Strictly above the rotor disc (dxy <= 0.58m): push down ONLY if not already too low
                above = rel_w[(dxy_c <= 0.58) & (rel_w[:, 2] >= 0.18) & (rel_w[:, 2] <= 1.10), 2]
                if above.size >= 2:
                    min_ceil = float(np.min(above))
                    max_vz_ceil = min(0.0, -0.95 * (1.10 - min_ceil))
                    if u_safe[2] > max_vz_ceil:
                        u_safe[2] = max_vz_ceil

        z_lo = z_min[i] if isinstance(z_min, (list, tuple, np.ndarray)) else z_min
        z_hi = z_max[i] if isinstance(z_max, (list, tuple, np.ndarray)) else z_max
        if z_lo is not None:
            min_vz = -2.0 * (positions[i, 2] - z_lo)
            if u_safe[2] < min_vz:
                u_safe[2] = min_vz
        if z_hi is not None:
            max_vz = 2.0 * (z_hi - positions[i, 2])
            if u_safe[2] > max_vz:
                u_safe[2] = max_vz

        speed = float(np.linalg.norm(u_safe))
        if speed > v_max:
            u_safe = u_safe * (v_max / speed)

        cmd_vels[i] = u_safe
        avoid_vecs[i] = u_safe - u_nom

    return cmd_vels, {
        "avoid_vecs": avoid_vecs,
        "nearest_obs_pts": nearest_obs_pts,
        "obs_dists": obs_dists,
        "min_obs_dist": min(obs_dists) if obs_dists else float("inf"),
        "min_uav_dist": min_uav_dist,
        "per_uav_min_pair": per_uav_min_pair,
    }

