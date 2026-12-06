#!/usr/bin/env python3
"""Pure-Python M2 Forest Trunk Detection & Multi-UAV (theta, z) Coverage Core.

Follows knowledge/domains/KB_forest.md rules strictly:
  1. Robust ground estimation: 2.0m cells using 5th-percentile Z + 3x3 cross-cell median filter
     (prevents both underground outlier pull-down and canopy-only false ground cells).
  2. 3D multi-slice vertical trunk clustering (NEVER 2D XY projection):
     slices AGL in [0.8, 3.2] m into 6 layers, clusters each layer, associates vertically,
     and requires >= 4 consecutive/distinct vertical slices to reject shrubs & hanging branches.
  3. Algebraic circle fit + RMS quality gate (rejects non-circular scatter; never invents circles).
  4. Unified (theta, z) cylindrical surface coverage over 12 azimuthal sectors (30 deg each),
     computing BOTH per-UAV single coverage and 3-UAV cooperative fused coverage from voxel bitmasks.
"""
import csv
import math
import os
from collections import deque
import numpy as np

from swarm_forest_metrics import (
    compute_2d_surface_coverage,
    evaluate_trunk_geometry,
    extract_vertical_column_peaks,
    fit_circle_huber,
    lookup_ground_z_fast,
)


def estimate_ground_grid(pts_xyz, cell_size=2.0, min_pts=5, max_jump_m=2.5):
    """Build robust ground height lookup dict (gx, gy) -> ground_z."""
    if pts_xyz is None or len(pts_xyz) == 0:
        return {}, 0.0, cell_size

    inv_c = 1.0 / float(cell_size)
    gx = np.floor(pts_xyz[:, 0] * inv_c).astype(np.int32)
    gy = np.floor(pts_xyz[:, 1] * inv_c).astype(np.int32)
    # Sort by (gx, gy) for vectorized group percentiles
    order = np.lexsort((gy, gx))
    gx_s = gx[order]
    gy_s = gy[order]
    z_s = pts_xyz[order, 2]

    diff = np.empty(len(gx_s), dtype=bool)
    diff[0] = True
    diff[1:] = (gx_s[1:] != gx_s[:-1]) | (gy_s[1:] != gy_s[:-1])
    starts = np.where(diff)[0]
    ends = np.append(starts[1:], len(gx_s))

    raw_grid = {}
    for s, e in zip(starts, ends):
        m = e - s
        if m < min_pts:
            continue
        key = (int(gx_s[s]), int(gy_s[s]))
        # Two-stage ground extraction:
        # 1) Reject 1-2 isolated underground outliers via 3rd-lowest anchor z0
        # 2) Take 20th percentile of floor band [z0, z0 + 0.80m] -> immune to BOTH
        #    dense trunk+canopy columns above AND hillside/noise dips below!
        seg = z_s[s:e]
        k0 = min(2, m - 1)
        z0 = float(np.partition(seg, k0)[k0])
        floor_band = seg[(seg >= z0) & (seg <= z0 + 0.80)]
        raw_grid[key] = float(np.percentile(floor_band, 20.0)) if floor_band.size >= 3 else z0

    if not raw_grid:
        fallback = float(np.percentile(pts_xyz[:, 2], 5.0))
        return {}, fallback, cell_size

    # Slope-safe cross-cell robustification (supports 30-60m mountain forest elevation changes!):
    # Instead of clamping to one flat global Z, compare each cell against its local 5x5 neighborhood
    # lower median so genuine mountain slopes are preserved while canopy-only cells (+3m jumps) are rejected.
    clean_grid = {}
    all_vals = list(raw_grid.values())
    global_ground = float(np.median(all_vals))
    for (cx, cy), gz in raw_grid.items():
        nbrs = []
        for dx in (-2, -1, 0, 1, 2):
            for dy in (-2, -1, 0, 1, 2):
                if dx == 0 and dy == 0:
                    continue
                v = raw_grid.get((cx + dx, cy + dy))
                if v is not None:
                    nbrs.append(v)
        if len(nbrs) >= 3:
            # 35th percentile of local 5x5 neighbors tracks slope while resisting elevated canopy neighbors
            ref_local = float(np.percentile(nbrs, 35.0))
            if gz - ref_local > max_jump_m or ref_local - gz > max_jump_m * 1.2:
                clean_grid[(cx, cy)] = ref_local
            else:
                clean_grid[(cx, cy)] = gz
        else:
            clean_grid[(cx, cy)] = gz

    return clean_grid, global_ground, cell_size


def sample_ground_z_from_grid(x, y, ground_grid, fallback_z=0.0, cell_size=2.0):
    """Smooth 3x3 local lookup of fused ground elevation at world (x, y). Returns (gz, found)."""
    if not ground_grid:
        return float(fallback_z), False
    inv_c = 1.0 / float(cell_size)
    cx = int(math.floor(float(x) * inv_c))
    cy = int(math.floor(float(y) * inv_c))
    v0 = ground_grid.get((cx, cy))
    vals = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            v = ground_grid.get((cx + dx, cy + dy))
            if v is not None:
                vals.append(v)
    if not vals:
        return float(fallback_z), False
    # Lower median (35th pct) resists any neighbor cell that still has hanging low branches
    med = float(np.percentile(vals, 35.0))
    if v0 is not None and abs(v0 - med) <= 1.2:
        return 0.5 * v0 + 0.5 * med, True
    return med, True


def lookup_ground_z(pts_xy, ground_grid, fallback_z, cell_size):
    """Vectorized O(N) ground Z lookup for N x 2 XY points."""
    return lookup_ground_z_fast(pts_xy, ground_grid, fallback_z, cell_size)


def _cluster_2d_grid(xy, grid_res=0.25, min_pts=3, max_span=1.6):
    """8-connected grid clustering on a single thin horizontal slice."""
    if len(xy) < min_pts:
        return []
    inv_g = 1.0 / float(grid_res)
    ix = np.floor(xy[:, 0] * inv_g).astype(np.int32)
    iy = np.floor(xy[:, 1] * inv_g).astype(np.int32)

    cell_pts = {}
    for idx in range(len(xy)):
        k = (int(ix[idx]), int(iy[idx]))
        cell_pts.setdefault(k, []).append(idx)

    visited = set()
    clusters = []
    for cell in cell_pts:
        if cell in visited:
            continue
        q = deque([cell])
        visited.add(cell)
        comp_indices = []
        while q:
            cx, cy = q.popleft()
            comp_indices.extend(cell_pts[(cx, cy)])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nb = (cx + dx, cy + dy)
                    if nb in cell_pts and nb not in visited:
                        visited.add(nb)
                        q.append(nb)
        if len(comp_indices) < min_pts:
            continue
        c_pts = xy[comp_indices]
        span_x = float(c_pts[:, 0].max() - c_pts[:, 0].min())
        span_y = float(c_pts[:, 1].max() - c_pts[:, 1].min())
        if span_x > max_span or span_y > max_span:
            continue
        clusters.append(
            {
                "cx": float(np.mean(c_pts[:, 0])),
                "cy": float(np.mean(c_pts[:, 1])),
                "n": len(comp_indices),
            }
        )
    return clusters


def fit_circle_kasa(xy):
    """Algebraic Kasa circle fit on N x 2 XY points. Returns (cx, cy, r, rms) or None."""
    if len(xy) < 5:
        return None
    x = xy[:, 0]
    y = xy[:, 1]
    xm, ym = float(np.mean(x)), float(np.mean(y))
    u = x - xm
    v = y - ym
    A = np.column_stack([2.0 * u, 2.0 * v, np.ones_like(u)])
    b = u * u + v * v
    try:
        sol, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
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
    dists = np.hypot(x - cx, y - cy)
    rms = float(np.sqrt(np.mean((dists - r) ** 2)))
    return cx, cy, r, rms


def detect_trunks_and_coverage(
    pts_xyz,
    uav_masks=None,
    agl_min=0.8,
    agl_max=3.2,
    n_slices=8,
    min_slices=4,
    r_min=0.08,
    r_max=0.65,
    n_theta=12,
    n_z=4,
    patch_min=2,
    bin_min=3,
    ring_tol=0.14,
    done_frac=0.95,
    max_gap_deg_lim=30.0,
    ground_cell=2.0,
    roi_bounds=None,
    occluded_map=None,
    return_ground=False,
):
    """Detect tree trunks via 5-stage 3D gate and compute true 2D (theta, z) >=95% coverage.

    Args:
      pts_xyz: (N, 3) float array in global world NWU frame
      uav_masks: optional (N,) uint8 bitmask array (bit 0=uav1, bit 1=uav2, bit 2=uav3).
      occluded_map: optional dict mapping 0.6m tree_key (kx, ky) -> iterable of (sec, z_layer).

    Returns:
      trees: list of dicts sorted by (x, y)
      trunk_band_xyz: (M, 3) points in clean trunk AGL band [agl_min, agl_max]
      summary: dict of stand completeness & multi-UAV synergy metrics
      (optional, if return_ground=True): ground_info dict {"grid", "fallback_z", "cell_size"}
    """
    empty_sum = {
        "n_trees": 0,
        "n_confirmed": 0,
        "n_candidates": 0,
        "n_done": 0,
        "done_rate": 0.0,
        "mean_cov_joint": 0.0,
        "mean_cov_2d_raw": 0.0,
        "mean_cov_fine": 0.0,
        "mean_cov_best_single": 0.0,
        "mean_synergy_gain": 0.0,
        "mean_max_gap_deg": 360.0,
        "ground_z_median": 0.0,
    }
    if pts_xyz is None or len(pts_xyz) == 0:
        if return_ground:
            return [], np.zeros((0, 3), dtype=np.float32), empty_sum, {"grid": {}, "fallback_z": 0.0, "cell_size": ground_cell}
        return [], np.zeros((0, 3), dtype=np.float32), empty_sum

    pts = np.asarray(pts_xyz, dtype=float)
    if uav_masks is None:
        masks = np.ones(len(pts), dtype=np.uint8)
    else:
        masks = np.asarray(uav_masks, dtype=np.uint8)

    ground_grid, fallback_z, cell_sz = estimate_ground_grid(pts, cell_size=ground_cell)
    gz = lookup_ground_z(pts[:, :2], ground_grid, fallback_z, cell_sz)
    agl = pts[:, 2] - gz

    band_mask = (agl >= agl_min) & (agl <= agl_max)
    if roi_bounds is not None:
        xmin, xmax, ymin, ymax = roi_bounds
        band_mask &= (
            (pts[:, 0] >= xmin)
            & (pts[:, 0] <= xmax)
            & (pts[:, 1] >= ymin)
            & (pts[:, 1] <= ymax)
        )
    band_pts = pts[band_mask]
    band_agl = agl[band_mask]
    band_masks = masks[band_mask]

    if len(band_pts) < 20:
        empty_sum["ground_z_median"] = float(fallback_z)
        if return_ground:
            return [], band_pts.astype(np.float32), empty_sum, {"grid": ground_grid, "fallback_z": fallback_z, "cell_size": cell_sz}
        return [], band_pts.astype(np.float32), empty_sum

    # 1. Extract vertical trunk center seeds via 3D vertical column density peaks + local prominence + NMS
    #    (immune to 3.8m-wide low evergreen pine branches that previously broke 2D connected-component max_span!)
    merged = extract_vertical_column_peaks(
        pts_xyz=pts,
        agl=agl,
        agl_min=agl_min,
        agl_max=agl_max,
        agl_tall=max(agl_max, 4.8),
        cell=0.20,
        n_z_band=n_slices,
        min_slices=min_slices,
        nms_r=2.1,
        roi_bounds=roi_bounds,
    )

    # 2. 5-stage 3D trunk geometry gate + true 2D (theta, z) >=95% coverage
    #    Pre-bucket band_pts into 1.0m XY spatial cells so per-tree lookup is O(1) even on 3M voxels!
    trees = []
    if merged:
        b_gx = np.floor(band_pts[:, 0]).astype(np.int32)
        b_gy = np.floor(band_pts[:, 1]).astype(np.int32)
        b_order = np.lexsort((b_gy, b_gx))
        b_gxs, b_gys = b_gx[b_order], b_gy[b_order]
        b_diff = np.empty(len(b_gxs), dtype=bool)
        b_diff[0] = True
        b_diff[1:] = (b_gxs[1:] != b_gxs[:-1]) | (b_gys[1:] != b_gys[:-1])
        b_st = np.where(b_diff)[0]
        b_en = np.append(b_st[1:], len(b_gxs))
        cell_idx_map = {(int(b_gxs[s]), int(b_gys[s])): b_order[s:e] for s, e in zip(b_st, b_en)}
    else:
        cell_idx_map = {}

    slice_edges = np.linspace(agl_min, agl_max, n_slices + 1)
    for t in merged:
        cx0 = int(math.floor(t["cx"]))
        cy0 = int(math.floor(t["cy"]))
        cand_chunks = []
        for ddx in (-1, 0, 1):
            for ddy in (-1, 0, 1):
                ch = cell_idx_map.get((cx0 + ddx, cy0 + ddy))
                if ch is not None:
                    cand_chunks.append(ch)
        if not cand_chunks:
            continue
        near_idx = np.concatenate(cand_chunks)
        dx = band_pts[near_idx, 0] - t["cx"]
        dy = band_pts[near_idx, 1] - t["cy"]
        d_xy = np.hypot(dx, dy)
        # Tight 0.55m core isolates solid trunk from surrounding low evergreen branches
        local_r = 0.55 if t.get("dense_foliage") else 0.65
        local_idx = near_idx[d_xy <= local_r]
        if len(local_idx) < 12:
            continue
        local_xyz = band_pts[local_idx]
        local_agl = band_agl[local_idx]
        local_masks = band_masks[local_idx]

        # Recompute per-slice centroids directly inside core cylinder for axis-drift gate
        slice_centers = []
        for s_idx in range(n_slices):
            z0, z1 = slice_edges[s_idx], slice_edges[s_idx + 1]
            sm = (local_agl >= z0) & (local_agl < z1) if s_idx < n_slices - 1 else (local_agl >= z0) & (local_agl <= z1)
            if int(np.count_nonzero(sm)) >= 2:
                slice_centers.append((float(np.mean(local_xyz[sm, 0])), float(np.mean(local_xyz[sm, 1]))))
        if len(slice_centers) < min_slices:
            continue

        geom = evaluate_trunk_geometry(
            local_xyz=local_xyz,
            track_cx=t["cx"],
            track_cy=t["cy"],
            n_slices=len(slice_centers),
            slice_centers=slice_centers,
            r_min=r_min,
            r_max=r_max,
            ring_tol=ring_tol,
        )
        if geom is None:
            continue

        cx, cy, r = geom["cx"], geom["cy"], geom["radius"]
        rr = np.hypot(local_xyz[:, 0] - cx, local_xyz[:, 1] - cy)
        ring_mask = (rr >= max(0.0, r - ring_tol)) & (rr <= r + ring_tol)
        if np.count_nonzero(ring_mask) < max(bin_min, 6):
            continue

        tkey = (int(round(cx / 0.6)), int(round(cy / 0.6)))
        occ_patches = occluded_map.get(tkey) if occluded_map else None

        cov_info = compute_2d_surface_coverage(
            ring_xy=local_xyz[ring_mask, :2],
            ring_agl=local_agl[ring_mask],
            ring_masks=local_masks[ring_mask],
            cx=cx,
            cy=cy,
            agl_min=agl_min,
            agl_max=agl_max,
            n_theta=n_theta,
            n_z=n_z,
            patch_min=patch_min,
            bin_min=bin_min,
            done_frac=done_frac,
            max_gap_deg_lim=max_gap_deg_lim,
            occluded_patches=occ_patches,
            status=geom["status"],
        )

        base_z = float(lookup_ground_z(np.array([[cx, cy]]), ground_grid, fallback_z, cell_sz)[0])
        tr_rec = {
            "x": cx,
            "y": cy,
            "ground_z": base_z,
            "radius": r,
            "rms": geom["rms"],
            "status": geom["status"],
            "verticality": geom["verticality"],
            "elongation": geom["elongation"],
            "shell_ratio": geom["shell_ratio"],
            "core_ratio": geom["core_ratio"],
            "axis_drift": geom["axis_drift"],
            "n_slices": len(slice_centers),
            "ring_pts": int(np.count_nonzero(ring_mask)),
        }
        tr_rec.update(cov_info)
        trees.append(tr_rec)

    trees.sort(key=lambda d: (round(d["x"], 1), round(d["y"], 1)))
    for tid, tr in enumerate(trees, 1):
        tr["id"] = tid

    n_trees = len(trees)
    n_confirmed = sum(1 for tr in trees if tr["status"] == "confirmed")
    n_candidates = n_trees - n_confirmed
    n_done = sum(1 for tr in trees if tr["done"])
    summary = {
        "n_trees": n_trees,
        "n_confirmed": n_confirmed,
        "n_candidates": n_candidates,
        "n_done": n_done,
        "done_rate": float(n_done) / float(n_trees) if n_trees > 0 else 0.0,
        "mean_cov_joint": float(np.mean([tr["cov_joint"] for tr in trees])) if n_trees > 0 else 0.0,
        "mean_cov_2d_raw": float(np.mean([tr["cov_2d_raw"] for tr in trees])) if n_trees > 0 else 0.0,
        "mean_cov_fine": float(np.mean([tr["cov_fine"] for tr in trees])) if n_trees > 0 else 0.0,
        "mean_cov_best_single": float(np.mean([tr["cov_best_single"] for tr in trees])) if n_trees > 0 else 0.0,
        "mean_synergy_gain": float(np.mean([tr["synergy_gain"] for tr in trees])) if n_trees > 0 else 0.0,
        "mean_max_gap_deg": float(np.mean([tr["max_gap_deg"] for tr in trees])) if n_trees > 0 else 360.0,
        "ground_z_median": float(fallback_z),
    }
    if return_ground:
        return trees, band_pts.astype(np.float32), summary, {"grid": ground_grid, "fallback_z": float(fallback_z), "cell_size": float(cell_sz)}
    return trees, band_pts.astype(np.float32), summary


def export_trees_csv(filepath, trees):
    """Export M2/Single-UAV 2D (theta, z) tree trunk coverage table with UTF-8 BOM."""
    os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
    with open(filepath, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "tree_id",
                "status",
                "x_m",
                "y_m",
                "ground_z_m",
                "radius_m",
                "n_slices",
                "ring_voxels",
                "cov_reachable_pct",
                "cov_2d_raw_pct",
                "cov_fine_144_pct",
                "occluded_pct",
                "max_gap_deg",
                "cov_uav1_pct",
                "cov_uav2_pct",
                "cov_uav3_pct",
                "synergy_gain_pct",
                "done_ge_95pct",
                "sector_layers_12",
                "missing_sectors",
            ]
        )
        for tr in trees:
            sec_layers = tr.get("sec_layers", [0] * 12)
            pattern = "".join(str(min(int(v), 9)) for v in sec_layers)
            w.writerow(
                [
                    tr["id"],
                    tr.get("status", "confirmed"),
                    f"{tr['x']:.2f}",
                    f"{tr['y']:.2f}",
                    f"{tr['ground_z']:.2f}",
                    f"{tr['radius']:.2f}",
                    tr["n_slices"],
                    tr["ring_pts"],
                    f"{tr.get('cov_reachable', tr['cov_joint'])*100:.1f}",
                    f"{tr.get('cov_2d_raw', tr['cov_joint'])*100:.1f}",
                    f"{tr.get('cov_fine', 0.0)*100:.1f}",
                    f"{tr.get('occluded_ratio', 0.0)*100:.1f}",
                    f"{tr.get('max_gap_deg', 0.0):.0f}",
                    f"{tr['cov_uav1']*100:.1f}",
                    f"{tr['cov_uav2']*100:.1f}",
                    f"{tr['cov_uav3']*100:.1f}",
                    f"{tr['synergy_gain']*100:.1f}",
                    "YES" if tr["done"] else "NO",
                    pattern,
                    ";".join(str(s) for s in tr["missing_sectors"]),
                ]
            )
