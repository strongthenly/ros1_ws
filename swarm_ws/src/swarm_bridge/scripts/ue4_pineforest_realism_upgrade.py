#!/usr/bin/env python3
"""Tier-4 UE4 Editor Python Script: Upgrade PineForestV4_Realism.umap (Photorealistic PBR).

Uses the proven UE4.27 EditorLevelLibrary.load_level + pine_terrain line-trace pattern
from add_dense_trees_v6.py. Run against a disk-copied PineForestV4_Realism.umap so the
original PineForestV4.umap stays 100% untouched!

Upgrades applied:
  1. Enables real physics collision (BlockAll) on pine saplings / foliage actors so low
     branches physically collide with PX4 instead of ghost pass-through.
  2. Scatters photorealistic PBR understory obstacles flush on `pine_terrain` (4.5 m clear pad):
       - 38 real 3D evergreen shrubs (pine_sapling_small_a/b/c)
       - 22 PBR-bark tree stumps (M_pine_tree_01_bark / M_fir_tree_01_bark)
       - 16 PBR-bark fallen logs (length 2.2..4.5 m)
       - 18 forest boulders (M_Ground_Real)
       - 16 thin tilted deadwood snags/poles (diameter 6..12 cm)
  3. Adds WindDirectionalSource (speed=1.8, strength=0.45) for foliage wind sway.
"""
import math
import random

try:
    import unreal
except ImportError:
    unreal = None

TARGET_LEVEL = "/Game/PineForestV4/PineForestV4_Realism"


def _get_player_start(actors):
    for a in actors:
        if a.get_class().get_name() == "PlayerStart" or "playerstart" in a.get_actor_label().lower():
            loc = a.get_actor_location()
            return float(loc.x), float(loc.y), float(loc.z)
    return 2976.0, 1362.0, 0.0


def _hit_terrain_z(world, x_cm, y_cm, ignore_actors, fallback_z=0.0):
    try:
        hr = unreal.SystemLibrary.line_trace_single(
            world,
            unreal.Vector(x_cm, y_cm, 30000.0),
            unreal.Vector(x_cm, y_cm, -30000.0),
            unreal.TraceTypeQuery.TRACE_TYPE_QUERY1,
            True,
            ignore_actors,
            unreal.DrawDebugTrace.NONE,
            True,
        )
    except Exception:
        return float(fallback_z)
    if hr is None:
        return float(fallback_z)
    if isinstance(hr, tuple):
        hr = [h for h in hr if isinstance(h, unreal.HitResult)]
        if not hr:
            return float(fallback_z)
        hr = hr[0]
    t = hr.to_tuple()
    if not t[0]:
        return float(fallback_z)
    return float(t[4].z)


def _load_first(paths):
    for p in paths:
        if unreal.EditorAssetLibrary.does_asset_exist(p):
            asset = unreal.EditorAssetLibrary.load_asset(p)
            if asset is not None:
                return asset
    return None


def upgrade_pineforest_realism(
    level_path=TARGET_LEVEL,
    roi_half_x_m=28.0,
    roi_half_y_m=26.0,
    n_shrubs=38,
    n_stumps=22,
    n_logs=16,
    n_boulders=18,
    n_snags=16,
    wind_speed=1.8,
    wind_strength=0.45,
    enable_pine_branch_collision=True,
    seed=2026,
):
    if unreal is None:
        raise RuntimeError("Run inside UE4 Editor / UE4Editor-Cmd Python environment.")

    rng = random.Random(int(seed))
    unreal.log(f"[Realism] Loading level: {level_path}")
    ok_load = unreal.EditorLevelLibrary.load_level(level_path)
    if not ok_load:
        raise RuntimeError(f"load_level failed for {level_path}")

    world = unreal.EditorLevelLibrary.get_editor_world()
    all_actors = list(unreal.EditorLevelLibrary.get_all_level_actors())

    # 0. Idempotent cleanup of previous RealismClutter_* actors
    removed = 0
    for a in all_actors:
        if a.get_actor_label().startswith("RealismClutter_"):
            unreal.EditorLevelLibrary.destroy_actor(a)
            removed += 1
    if removed:
        unreal.log(f"[Realism] Removed {removed} old RealismClutter_* actors.")
        all_actors = list(unreal.EditorLevelLibrary.get_all_level_actors())

    ps_x, ps_y, ps_z = _get_player_start(all_actors)
    ignore_non_terrain = [a for a in all_actors if a.get_actor_label() != "pine_terrain"]
    unreal.log(f"[Realism] Loaded {len(all_actors)} actors | PlayerStart=({ps_x:.1f},{ps_y:.1f},{ps_z:.1f})cm")

    # 1. Enable real physics collision (BlockAll) on pine saplings / foliage actors
    pine_col_cnt = 0
    if enable_pine_branch_collision:
        for a in all_actors:
            nm = a.get_name().lower()
            lbl = a.get_actor_label().lower()
            if any(k in nm or k in lbl for k in ("pine", "sapling", "fir", "tree")) and lbl != "pine_terrain":
                for comp in a.get_components_by_class(unreal.StaticMeshComponent):
                    comp.set_collision_profile_name("BlockAll")
                    comp.set_collision_enabled(unreal.CollisionEnabled.QUERY_AND_PHYSICS)
                    pine_col_cnt += 1
        unreal.log(f"[Realism] Enabled BlockAll collision on {pine_col_cnt} pine StaticMeshComponents.")

    # Load real PBR pine sapling shrubs + PBR bark/ground materials
    shrub_meshes = [
        m for m in (
            _load_first(["/Game/PineForestV3/Pine/pine_sapling_small_1k_pine_sapling_small_a"]),
            _load_first(["/Game/PineForestV3/Pine/pine_sapling_small_1k_pine_sapling_small_b"]),
            _load_first(["/Game/PineForestV3/Pine/pine_sapling_small_1k_pine_sapling_small_c"]),
        ) if m is not None
    ]
    mat_barks = [
        m for m in (
            _load_first(["/Game/PineForestV7/Mat/M_pine_tree_01_bark"]),
            _load_first(["/Game/PineForestV7/Mat/M_fir_tree_01_bark"]),
            _load_first(["/Game/PineForestV7/Mat/M_pine_sapling_medium_bark"]),
            _load_first(["/Game/PineForestV3/M_PineBark"]),
        ) if m is not None
    ]
    mat_ground = _load_first(["/Game/PineForestV7/Mat/M_Ground_Real", "/Game/PineForestV3/M_Ground_PBR"])
    mesh_cyl = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Cylinder.Cylinder")
    mesh_sph = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Sphere.Sphere")
    unreal.log(f"[Realism] Assets ready: shrubs={len(shrub_meshes)} barks={len(mat_barks)} ground={mat_ground is not None}")

    def spawn_mesh(label, mesh, mat, x_cm, y_cm, z_cm, rot_deg, scale_xyz):
        act = unreal.EditorLevelLibrary.spawn_actor_from_class(
            unreal.StaticMeshActor, unreal.Vector(x_cm, y_cm, z_cm), unreal.Rotator(rot_deg[0], rot_deg[1], rot_deg[2])
        )
        act.set_actor_label(label)
        smc = act.static_mesh_component
        smc.set_static_mesh(mesh)
        if mat is not None:
            smc.set_material(0, mat)
        smc.set_world_scale3d(unreal.Vector(*scale_xyz))
        smc.set_collision_profile_name("BlockAll")
        smc.set_collision_enabled(unreal.CollisionEnabled.QUERY_AND_PHYSICS)
        return act

    def sample_xy_cm():
        for _ in range(120):
            dx = rng.uniform(-roi_half_x_m * 100.0, roi_half_x_m * 100.0)
            dy = rng.uniform(-roi_half_y_m * 100.0, roi_half_y_m * 100.0)
            if math.hypot(dx, dy) >= 450.0:  # keep 4.5 m clear takeoff pad
                return ps_x + dx, ps_y + dy
        return ps_x + 650.0, ps_y + 650.0

    # 2a. Real 3D PBR low evergreen shrubs (pine_sapling_small_a/b/c)
    for k in range(n_shrubs):
        x, y = sample_xy_cm()
        gz = _hit_terrain_z(world, x, y, ignore_non_terrain, ps_z)
        if shrub_meshes:
            m = rng.choice(shrub_meshes)
            s_xy = rng.uniform(0.55, 1.10)
            s_z = rng.uniform(0.45, 0.85)
            spawn_mesh(f"RealismClutter_Shrub_{k:02d}", m, None, x, y, gz - 5.0, (0.0, rng.uniform(0, 360), 0.0), (s_xy, s_xy, s_z))
        else:
            s = rng.uniform(0.7, 1.2)
            spawn_mesh(f"RealismClutter_Shrub_{k:02d}", mesh_sph, mat_ground, x, y, gz + 35.0 * s, (0.0, rng.uniform(0, 360), 0.0), (s, s, 0.8 * s))

    # 2b. PBR-bark tree stumps (height 0.45..0.95 m)
    for k in range(n_stumps):
        x, y = sample_xy_cm()
        gz = _hit_terrain_z(world, x, y, ignore_non_terrain, ps_z)
        r = rng.uniform(0.32, 0.65)
        h = rng.uniform(0.45, 0.95)
        bm = rng.choice(mat_barks) if mat_barks else mat_ground
        spawn_mesh(f"RealismClutter_Stump_{k:02d}", mesh_cyl, bm, x, y, gz + 45.0 * h, (rng.uniform(-4, 4), rng.uniform(0, 360), 0.0), (r, r, h))

    # 2c. PBR-bark fallen horizontal logs (length 2.2..4.5 m, diameter 0.25..0.42 m)
    for k in range(n_logs):
        x, y = sample_xy_cm()
        gz = _hit_terrain_z(world, x, y, ignore_non_terrain, ps_z)
        d = rng.uniform(0.25, 0.42)
        L = rng.uniform(2.2, 4.5)
        bm = rng.choice(mat_barks) if mat_barks else mat_ground
        spawn_mesh(f"RealismClutter_Log_{k:02d}", mesh_cyl, bm, x, y, gz + 20.0 * d, (90.0, rng.uniform(0, 360), 0.0), (d, d, L))

    # 2d. Moss/earth forest boulders (height 0.5..1.0 m)
    for k in range(n_boulders):
        x, y = sample_xy_cm()
        gz = _hit_terrain_z(world, x, y, ignore_non_terrain, ps_z)
        sx, sy, sz = rng.uniform(0.7, 1.3), rng.uniform(0.7, 1.3), rng.uniform(0.5, 0.95)
        spawn_mesh(f"RealismClutter_Boulder_{k:02d}", mesh_sph, mat_ground, x, y, gz + 22.0 * sz, (rng.uniform(-15, 15), rng.uniform(0, 360), 0.0), (sx, sy, sz))

    # 2e. Thin tilted deadwood snags / dry poles (diameter 6..12 cm, height 2.5..4.2 m)
    for k in range(n_snags):
        x, y = sample_xy_cm()
        gz = _hit_terrain_z(world, x, y, ignore_non_terrain, ps_z)
        d = rng.uniform(0.06, 0.12)
        h = rng.uniform(2.5, 4.2)
        bm = rng.choice(mat_barks) if mat_barks else mat_ground
        spawn_mesh(f"RealismClutter_Snag_{k:02d}", mesh_cyl, bm, x, y, gz + 48.0 * h, (rng.uniform(-14, 14), rng.uniform(0, 360), 0.0), (d, d, h))

    # 3. Dynamic forest wind (WindDirectionalSource)
    wind = unreal.EditorLevelLibrary.spawn_actor_from_class(
        unreal.WindDirectionalSource, unreal.Vector(ps_x, ps_y, ps_z + 600.0), unreal.Rotator(0.0, 35.0, 0.0)
    )
    wind.set_actor_label("RealismClutter_ForestWind")
    wcomp = wind.get_component_by_class(unreal.WindDirectionalSourceComponent)
    if wcomp is not None:
        wcomp.set_editor_property("strength", float(wind_strength))
        wcomp.set_editor_property("speed", float(wind_speed))

    # 4. Save level & write verification log
    ok_save = unreal.EditorLevelLibrary.save_current_level()
    summary = (
        f"[Realism] SUCCESS! Saved {level_path} (ok={ok_save}) | total_actors={len(unreal.EditorLevelLibrary.get_all_level_actors())} | "
        f"pine_col={pine_col_cnt} | shrubs={n_shrubs} stumps={n_stumps} logs={n_logs} boulders={n_boulders} snags={n_snags} + Wind\n"
    )
    unreal.log(summary)
    try:
        with open(r"E:\AirSim\Unreal\Environments\Blocks\Saved\realism_upgrade_result.txt", "w", encoding="utf-8") as f:
            f.write(summary)
    except Exception:
        pass
    try:
        unreal.SystemLibrary.quit_editor()
    except Exception:
        pass


if __name__ == "__main__":
    upgrade_pineforest_realism()
