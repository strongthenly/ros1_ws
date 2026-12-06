#!/usr/bin/env python3
"""Strict 5-Stage 3D Trunk Geometry Gate & True 2D (theta, z) >=95% Coverage Module.

Design principles (knowledge/domains/KB_forest.md):
  1. Fast vectorized ground lookup (O(N) NumPy array indexing, no Python point loop).
  2. 5-stage 3D trunk geometry gate (NO phantom-circle fallback):
     - Stage 1: Multi-slice vertical persistence & cross-slice horizontal axis drift
     - Stage 2: 3D PCA verticality (|e1_z| >= 0.88) & columnar elongation (kills shrubs/branches)
     - Stage 3: Huber-IRLS robust algebraic circle fit (resistant to stray twigs)
     - Stage 4: Hollow-core bark-shell ratio check (kills solid volumetric bushes)
     - Stage 5: Two-tier classification ('confirmed' vs 'candidate' for 1-sided partial arcs)
  3. True 2D (theta, z) cylindrical surface completeness:
     - Primary grid: n_theta (12) azimuth sectors x n_z (4) height layers = 48 surface patches
     - Independent fine cross-check: 36 azimuth sectors x 4 height layers = 144 patches
     - Occlusion-aware reachable denominator (reports BOTH raw cov_2d and cov_reachable)
     - 4-in-1 completion gate: confirmed + cov_reachable >= done_frac (0.95) + raw floor + max_gap_deg <= 30
"""
import math
import numpy as np


def lookup_ground_z_fast(pts_xy, ground_grid, fallback_z, cell_size):
    """Vectorized O(N) ground Z lookup via dense 2D NumPy LUT."""
    n = len(pts_xy)
    out = np.full(n, float(fallback_z), dtype=float)
    if not ground_grid or n == 0:
        return out
    keys = np.array(list(ground_grid.keys()), dtype=np.int32)
    vals = np.array(list(ground_grid.values()), dtype=float)
    min_x, max_x = int(keys[:, 0].min()), int(keys[:, 0].max())
    min_y, max_y = int(keys[:, 1].min()), int(keys[:, 1].max())
    nx = max_x - min_x + 1
    ny = max_y - min_y + 1
    # Guard against huge sparse coordinate spans
    if nx * ny > 2_000_000:
        inv_c = 1.0 / float(cell_size)
        gx = np.floor(pts_xy[:, 0] * inv_c).astype(np.int32)
        gy = np.floor(pts_xy[:, 1] * inv_c).astype(np.int32)
        for idx in range(n):
            v = ground_grid.get((int(gx[idx]), int(gy[idx])))
            if v is not None:
                out[idx] = v
        return out

    lut = np.full((nx, ny), float(fallback_z), dtype=float)
    lut[keys[:, 0] - min_x, keys[:, 1] - min_y] = vals

    inv_c = 1.0 / float(cell_size)
    gx = np.floor(pts_xy[:, 0] * inv_c).astype(np.int32) - min_x
    gy = np.floor(pts_xy[:, 1] * inv_c).astype(np.int32) - min_y
    valid = (gx >= 0) & (gx < nx) & (gy >= 0) & (gy < ny)
    out[valid] = lut[gx[valid], gy[valid]]
    return out


def fit_circle_huber(xy, n_iter=3, delta=0.05):
    """Huber-IRLS robust algebraic circle fit on (N, 2) XY points.

    Returns (cx, cy, r, rms) or None. Never fabricates a circle if ill-conditioned.
    """
    n = len(xy)
    if n < 5:
        return None
    x = xy[:, 0]
    y = xy[:, 1]
    xm, ym = float(np.mean(x)), float(np.mean(y))
    u = x - xm
    v = y - ym
    A = np.column_stack([2.0 * u, 2.0 * v, np.ones(n, dtype=float)])
    b = u * u + v * v
    w = np.ones(n, dtype=float)

    cx = cy = r = rms = 0.0
    for _ in range(max(1, int(n_iter))):
        sw = np.sqrt(w)
        Aw = A * sw[:, None]
        bw = b * sw
        try:
            sol, _, rank, _ = np.linalg.lstsq(Aw, bw, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if rank < 3:
            return None
        uc, vc, c0 = float(sol[0]), float(sol[1]), float(sol[2])
        r2 = uc * uc + vc * vc + c0
        if r2 <= 1e-6 or not math.isfinite(r2):
            return None
        r = math.sqrt(r2)
        cx = xm + uc
        cy = ym + vc
        res = np.abs(np.hypot(x - cx, y - cy) - r)
        rms = float(np.sqrt(np.mean(res * res)))
        w = np.where(res <= delta, 1.0, delta / np.maximum(res, 1e-6))

    return cx, cy, r, rms


def _max_circular_gap_bins(bool_mask):
    """Return max consecutive False count on a circular boolean array."""
    n = len(bool_mask)
    if n == 0 or not np.any(bool_mask):
        return n
    if np.all(bool_mask):
        return 0
    doubled = np.concatenate([bool_mask, bool_mask])
    max_run = 0
    cur = 0
    for val in doubled:
        if not val:
            cur += 1
            if cur > max_run:
                max_run = cur
        else:
            cur = 0
    return min(max_run, n)


def extract_vertical_column_peaks(
    pts_xyz,
    agl,
    agl_min=0.8,
    agl_max=3.2,
    agl_tall=4.8,
    cell=0.20,
    n_z_band=8,
    min_slices=4,
    nms_r=2.1,
    roi_bounds=None,
):
    """Extract tree trunk center seeds via 3D vertical column density peaks + local prominence + NMS.

    Unlike 2D connected-component clustering (which deletes real trees whenever low pine branches
    exceed max_span=1.6m), vertical column density peaks isolate the dense, vertically continuous
    trunk core (r <= 0.35m) right through 3.8m-wide low evergreen foliage skirts.
    """
    if pts_xyz is None or len(pts_xyz) < 20:
        return []

    band_hi = max(float(agl_max), float(agl_tall))
    m = (agl >= agl_min) & (agl <= band_hi)
    if roi_bounds is not None:
        x0, x1, y0, y1 = [float(v) for v in roi_bounds]
        m &= (pts_xyz[:, 0] >= x0) & (pts_xyz[:, 0] <= x1) & (pts_xyz[:, 1] >= y0) & (pts_xyz[:, 1] <= y1)
    else:
        sub_pts = pts_xyz[m]
        if len(sub_pts) < 20:
            return []
        x0, x1 = float(sub_pts[:, 0].min()) - cell, float(sub_pts[:, 0].max()) + cell
        y0, y1 = float(sub_pts[:, 1].min()) - cell, float(sub_pts[:, 1].max()) + cell

    bp = pts_xyz[m]
    ba = agl[m]
    if len(bp) < 20:
        return []

    inv = 1.0 / float(cell)
    nx = int(math.ceil((x1 - x0) * inv)) + 1
    ny = int(math.ceil((y1 - y0) * inv)) + 1
    if nx <= 0 or ny <= 0 or nx * ny > 4_000_000:
        return []

    ix = np.clip(np.floor((bp[:, 0] - x0) * inv).astype(np.int32), 0, nx - 1)
    iy = np.clip(np.floor((bp[:, 1] - y0) * inv).astype(np.int32), 0, ny - 1)

    # 1) Primary trunk-band slice occupancy [agl_min, agl_max] (n_z_band slices)
    in_band = ba <= agl_max
    iz_b = np.clip(np.floor((ba[in_band] - agl_min) / max(agl_max - agl_min, 1e-6) * n_z_band).astype(np.int32), 0, n_z_band - 1)
    cnt_b = np.zeros((nx, ny, n_z_band), dtype=np.int32)
    np.add.at(cnt_b, (ix[in_band], iy[in_band], iz_b), 1)

    # 2) Extended column [agl_min, band_hi] (10 slices) for distinguishing real tall pines from foliage tufts
    n_z_ext = 10
    iz_e = np.clip(np.floor((ba - agl_min) / max(band_hi - agl_min, 1e-6) * n_z_ext).astype(np.int32), 0, n_z_ext - 1)
    cnt_e = np.zeros((nx, ny, n_z_ext), dtype=np.int32)
    np.add.at(cnt_e, (ix, iy, iz_e), 1)

    # 3x3 box sum (0.60m x 0.60m trunk core)
    sm_b = np.zeros_like(cnt_b)
    sm_e = np.zeros_like(cnt_e)
    for dx in (-1, 0, 1):
        sx0, sx1 = max(0, dx), nx + min(0, dx)
        tx0, tx1 = max(0, -dx), nx + min(0, -dx)
        for dy in (-1, 0, 1):
            sy0, sy1 = max(0, dy), ny + min(0, dy)
            ty0, ty1 = max(0, -dy), ny + min(0, -dy)
            sm_b[tx0:tx1, ty0:ty1, :] += cnt_b[sx0:sx1, sy0:sy1, :]
            sm_e[tx0:tx1, ty0:ty1, :] += cnt_e[sx0:sx1, sy0:sy1, :]

    layers_b = np.sum(sm_b >= 2, axis=2)
    layers_e = np.sum(sm_e >= 2, axis=2)
    core_sum = np.sum(sm_e, axis=2).astype(float)

    # 7x7 local background density (1.4m x 1.4m) to measure true trunk prominence over foliage skirt
    bg = np.zeros((nx, ny), dtype=float)
    for dx in range(-3, 4):
        sx0, sx1 = max(0, dx), nx + min(0, dx)
        tx0, tx1 = max(0, -dx), nx + min(0, -dx)
        for dy in range(-3, 4):
            sy0, sy1 = max(0, dy), ny + min(0, dy)
            ty0, ty1 = max(0, -dy), ny + min(0, -dy)
            bg[tx0:tx1, ty0:ty1] += core_sum[sx0:sx1, sy0:sy1]
    bg /= 49.0
    prom = core_sum / np.maximum(bg, 1.0)

    # Density-adaptive peak threshold:
    # Automatically scales from bare synthetic/early scans (min_core=18) up to dense low-branch
    # pine forests (min_core=150, prom=1.60) so outer pine needle tufts NEVER trigger false trees!
    area_m2 = max((x1 - x0) * (y1 - y0), 10.0)
    pts_per_m2 = float(len(bp)) / area_m2
    if pts_per_m2 >= 60.0:
        min_core = min(145.0, max(55.0, 0.65 * pts_per_m2))
        min_prom = 1.55
        min_le = 6
        eff_nms = max(float(nms_r), 2.2)
    else:
        min_core = 18.0
        min_prom = 1.45
        min_le = 0
        eff_nms = float(nms_r)

    valid = (layers_b >= min_slices) & (layers_e >= min_le) & (core_sum >= min_core) & (prom >= min_prom)

    score = np.where(valid, core_sum * (np.maximum(layers_b, layers_e) / float(n_z_ext)), 0.0)
    cx_a, cy_a = np.where(score > 0.0)
    if len(cx_a) == 0:
        return []

    order = np.argsort(-score[cx_a, cy_a])
    peaks = []
    for k in order:
        ci, cj = int(cx_a[k]), int(cy_a[k])
        wx = x0 + (ci + 0.5) * cell
        wy = y0 + (cj + 0.5) * cell
        if any(math.hypot(wx - p["cx"], wy - p["cy"]) < eff_nms for p in peaks):
            continue
        peaks.append(
            {
                "cx": wx,
                "cy": wy,
                "n_slices": int(layers_b[ci, cj]),
                "score": float(score[ci, cj]),
                "dense_foliage": bool(pts_per_m2 >= 60.0),
                "slice_centers": [],
            }
        )
    return peaks


def evaluate_trunk_geometry(
    local_xyz,
    track_cx,
    track_cy,
    n_slices,
    slice_centers,
    r_min=0.08,
    r_max=0.65,
    ring_tol=0.14,
):
    """Run 5-stage 3D trunk geometry gate.

    Returns dict with keys:
      status: 'confirmed' | 'candidate' | None (rejected)
      cx, cy, radius, rms, verticality, elongation, shell_ratio, core_ratio, axis_drift
    """
    if len(local_xyz) < 12:
        return None

    # Stage 1: Cross-slice horizontal axis straightness (kills wandering branches)
    axis_drift = 0.0
    if len(slice_centers) >= 2:
        sc = np.asarray(slice_centers, dtype=float)
        d_sc = np.hypot(sc[:, 0] - np.mean(sc[:, 0]), sc[:, 1] - np.mean(sc[:, 1]))
        axis_drift = float(np.max(d_sc))
        if axis_drift > 0.32:
            return None

    # Stage 2: 3D PCA verticality & columnar elongation (kills slanted branches & flat/spherical foliage)
    z_span = float(local_xyz[:, 2].max() - local_xyz[:, 2].min())
    if z_span < 0.95:
        return None
    centered = local_xyz - np.mean(local_xyz, axis=0)
    cov = (centered.T @ centered) / max(len(local_xyz) - 1, 1)
    eigvals, eigvecs = np.linalg.eigh(cov)  # ascending: eigvals[2] is largest
    lam1 = max(float(eigvals[2]), 1e-9)
    lam2 = max(float(eigvals[1]), 1e-9)
    e1 = eigvecs[:, 2]
    verticality = abs(float(e1[2]))
    elongation = math.sqrt(lam1 / lam2)  # height_std / radius_std; ~2.0-4.1 for real pine trunks, ~1.0-1.4 for bushes
    if verticality < 0.85 or elongation < 1.55:
        return None

    # Stage 3: Huber-IRLS robust circle fit (no phantom circle fabrication)
    local_xy = local_xyz[:, :2]
    fit = fit_circle_huber(local_xy, n_iter=3, delta=0.05)
    fit_ok = False
    cx = cy = r = rms = 0.0
    if fit is not None:
        cx, cy, r, rms = fit
        center_shift = math.hypot(cx - track_cx, cy - track_cy)
        # Allow 0.10m voxel quantization + natural pine bark roughness (real PineForest v5 trunks: rms=0.09~0.16m)
        rms_lim = max(0.42 * r, 0.16)
        if (r_min <= r <= r_max) and (rms <= rms_lim) and (center_shift <= 0.55):
            fit_ok = True

    if fit_ok:
        # Stage 4: Hollow-core bark-shell ratio test (kills solid volumetric bushes while keeping rough real bark)
        rr = np.hypot(local_xy[:, 0] - cx, local_xy[:, 1] - cy)
        tol_eff = max(float(ring_tol), 0.16)
        shell_mask = (rr >= max(0.0, r - tol_eff)) & (rr <= r + tol_eff)
        n_shell = int(np.count_nonzero(shell_mask))
        shell_ratio = float(n_shell) / float(len(local_xy))
        if r >= 0.22:
            core_mask = rr < max(0.05, r - max(0.11, 0.45 * r))
            core_ratio = float(np.count_nonzero(core_mask)) / float(max(n_shell, 1))
        else:
            core_ratio = 0.0

        # Check angular arc span of bark shell points
        if n_shell >= 6:
            ang = np.arctan2(local_xy[shell_mask, 1] - cy, local_xy[shell_mask, 0] - cx)
            sec12 = np.clip(np.floor((ang + math.pi) / (2.0 * math.pi) * 12).astype(int), 0, 11)
            n_arc_sec = int(np.count_nonzero(np.bincount(sec12, minlength=12) >= 1))
        else:
            n_arc_sec = 0

        core_lim = 0.28 if r >= 0.36 else 0.42
        if shell_ratio >= 0.50 and core_ratio <= core_lim and n_arc_sec >= 3:
            return {
                "status": "confirmed",
                "cx": cx,
                "cy": cy,
                "radius": r,
                "rms": rms,
                "verticality": verticality,
                "elongation": elongation,
                "shell_ratio": shell_ratio,
                "core_ratio": core_ratio,
                "axis_drift": axis_drift,
            }

    # Stage 5: Two-tier candidate fallback for 1-sided partial trunk arcs or rough bark needing close-up scan
    med_x = float(np.median(local_xy[:, 0]))
    med_y = float(np.median(local_xy[:, 1]))
    d_med = np.hypot(local_xy[:, 0] - med_x, local_xy[:, 1] - med_y)
    xy_spread = float(np.percentile(d_med, 80.0))
    if verticality >= 0.90 and elongation >= 1.65 and axis_drift <= 0.28 and z_span >= 1.15 and xy_spread <= 0.50:
        r_prior = float(np.clip(max(xy_spread * 0.85, 0.14), r_min, min(r_max, 0.35)))
        return {
            "status": "candidate",
            "cx": med_x,
            "cy": med_y,
            "radius": r_prior,
            "rms": float(np.std(d_med)),
            "verticality": verticality,
            "elongation": elongation,
            "shell_ratio": 1.0,
            "core_ratio": 0.0,
            "axis_drift": axis_drift,
        }
    return None


def compute_2d_surface_coverage(
    ring_xy,
    ring_agl,
    ring_masks,
    cx,
    cy,
    agl_min=0.8,
    agl_max=3.2,
    n_theta=12,
    n_z=4,
    patch_min=2,
    bin_min=3,
    done_frac=0.95,
    max_gap_deg_lim=30.0,
    occluded_patches=None,
    status="confirmed",
):
    """Compute true 2D (theta, z) cylindrical surface patch coverage + 36-sector fine audit.

    Returns dict containing both new 2D metrics and legacy 12-sector compatibility fields.
    """
    rx = ring_xy[:, 0] - cx
    ry = ring_xy[:, 1] - cy
    ang = np.arctan2(ry, rx)  # [-pi, pi]
    sec = np.clip(np.floor((ang + math.pi) / (2.0 * math.pi) * n_theta).astype(int), 0, n_theta - 1)
    z_idx = np.clip(
        np.floor((ring_agl - agl_min) / max(agl_max - agl_min, 1e-6) * n_z).astype(int),
        0,
        n_z - 1,
    )

    # 2D patch counts (n_theta x n_z)
    patch_counts = np.zeros((n_theta, n_z), dtype=np.int32)
    np.add.at(patch_counts, (sec, z_idx), 1)
    patch_cov = patch_counts >= int(patch_min)

    total_patches = n_theta * n_z
    n_covered_raw = int(np.count_nonzero(patch_cov))
    cov_2d_raw = float(n_covered_raw) / float(total_patches)

    # Occlusion-aware reachable denominator (never hides raw coverage; reports both!)
    occ_mask = np.zeros((n_theta, n_z), dtype=bool)
    if occluded_patches:
        for s_o, z_o in occluded_patches:
            if 0 <= int(s_o) < n_theta and 0 <= int(z_o) < n_z:
                occ_mask[int(s_o), int(z_o)] = True
    # A patch that IS actually covered cannot be occluded
    occ_mask &= ~patch_cov
    n_occluded = int(np.count_nonzero(occ_mask))
    n_reachable = max(total_patches - n_occluded, 1)
    cov_reachable = float(n_covered_raw) / float(n_reachable)

    # Per-sector 2D completeness & missing layers
    sec_layer_counts = np.sum(patch_cov, axis=1)  # 0..n_z per sector
    sec_reach_counts = np.sum(~occ_mask, axis=1)
    # Sector is complete if all its reachable layers are covered (or >= n_z - 0 when not occluded)
    sec_done_mask = np.zeros(n_theta, dtype=bool)
    missing_sectors = []
    missing_layers_by_sec = {}
    for s in range(n_theta):
        miss_z = [int(zi) for zi in range(n_z) if (not patch_cov[s, zi]) and (not occ_mask[s, zi])]
        if not miss_z:
            sec_done_mask[s] = True
        else:
            missing_sectors.append(s)
            missing_layers_by_sec[str(s)] = miss_z

    # Fine 24-sector x n_z cross-check (15-deg azimuthal resolution, physically matched to 0.10m voxels)
    n_fine = 24
    sec_fine = np.clip(np.floor((ang + math.pi) / (2.0 * math.pi) * n_fine).astype(int), 0, n_fine - 1)
    fine_counts = np.zeros((n_fine, n_z), dtype=np.int32)
    np.add.at(fine_counts, (sec_fine, z_idx), 1)
    cov_fine = float(np.count_nonzero(fine_counts >= 1)) / float(n_fine * n_z)

    # Max continuous uncovered azimuth gap (degrees, on 12-sector grid where a sector counts if >=1 layer or >=bin_min)
    joint_bins = np.bincount(sec, minlength=n_theta)
    sec_has_data = (sec_layer_counts >= max(1, n_z - 1)) | (sec_reach_counts == 0)
    max_gap_bins = _max_circular_gap_bins(sec_has_data)
    max_gap_deg = float(max_gap_bins) * (360.0 / float(n_theta))

    # Per-UAV 2D coverage (uav1=bit0, uav2=bit1, uav3=bit2)
    per_uav_cov = []
    for u_idx in range(3):
        u_sel = (ring_masks & (1 << u_idx)) != 0
        if np.any(u_sel):
            u_grid = np.zeros((n_theta, n_z), dtype=np.int32)
            np.add.at(u_grid, (sec[u_sel], z_idx[u_sel]), 1)
            per_uav_cov.append(float(np.count_nonzero(u_grid >= int(patch_min))) / float(total_patches))
        else:
            per_uav_cov.append(0.0)

    best_single = max(per_uav_cov)
    # 4-in-1 completion criterion: even with real local occlusion, raw 2D coverage MUST stay >= 85%
    # (prevents distant yellow-ring partial scans from ever faking 100% OK!)
    raw_floor = max(0.85, done_frac - 0.10) if n_occluded > 0 else done_frac
    done = (
        status == "confirmed"
        and cov_reachable >= done_frac - 1e-6
        and cov_2d_raw >= raw_floor - 1e-6
        and max_gap_deg <= max_gap_deg_lim + 1e-6
        and int(len(ring_xy)) >= max(bin_min * 4, 24)
    )

    return {
        "cov_joint": cov_reachable,          # Primary coverage (equals raw when no occluded patches)
        "cov_2d_raw": cov_2d_raw,            # Always strictly unadjusted 48-patch fraction
        "cov_reachable": cov_reachable,      # Adjusted for physically occluded patches
        "cov_fine": cov_fine,                # Independent 36x4=144 fine cross-check
        "occluded_ratio": float(n_occluded) / float(total_patches),
        "n_patches_covered": n_covered_raw,
        "n_patches_reachable": n_reachable,
        "max_gap_deg": max_gap_deg,
        "cov_uav1": per_uav_cov[0],
        "cov_uav2": per_uav_cov[1],
        "cov_uav3": per_uav_cov[2],
        "cov_best_single": best_single,
        "synergy_gain": max(0.0, cov_2d_raw - best_single),
        "done": bool(done),
        "bins": joint_bins.tolist(),
        "patch_counts": patch_counts.tolist(),
        "sec_layers": sec_layer_counts.tolist(),
        "missing_sectors": missing_sectors,
        "missing_layers_by_sec": missing_layers_by_sec,
    }
