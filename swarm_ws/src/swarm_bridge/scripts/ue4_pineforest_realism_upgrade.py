#!/usr/bin/env python3
"""Tier-4 UE4 Editor Python Script: Upgrade PineForestV4 -> PineForestV4_Realism.

Run inside Unreal Editor (Blocks.uproject -> PineForestV4.umap):
  File -> Execute Python Script -> select this file (or run from UE4 Python Console).

What it does (NON-DESTRUCTIVE — saves as a NEW level /Game/PineForestV4/PineForestV4_Realism):
  1. Enables real physics collision (BlockAll) on pine foliage/sapling actors so low branches
     physically collide with the drone instead of allowing ghost pass-through.
  2. Procedurally scatters realistic under-canopy forest clutter across the ROI while keeping
     a 4.5 m clear takeoff zone around PlayerStart:
       - Low volumetric shrubs/bushes (stress-tests 5-stage hollow-bark trunk gate!)
       - Fallen logs & tree stumps (stress-tests terrain floor + low obstacle clearance!)
       - Understory rocks/boulders & thin vertical snag poles (stress-tests 0.5 m occ_cells!)
  3. Spawns a WindDirectionalSource actor (speed=1.8, strength=0.45) for realistic foliage sway.
  4. Tags every added actor with 'RealismClutter' so you can cleanly delete or re-generate anytime.
"""
import math
import random

try:
    import unreal
except ImportError:
    unreal = None


def _get_player_start_xy(actors):
    for a in actors:
        if isinstance(a, unreal.PlayerStart) or "playerstart" in a.get_name().lower():
            loc = a.get_actor_location()
            return float(loc.x), float(loc.y), float(loc.z)
    return 2976.0, 1362.0, 0.0  # PineForestV4 default PlayerStart in UE4 cm


def _ground_z_trace(world, x_cm, y_cm, fallback_z=0.0):
    start = unreal.Vector(x_cm, y_cm, fallback_z + 2500.0)
    end = unreal.Vector(x_cm, y_cm, fallback_z - 2500.0)
    hit = unreal.SystemLibrary.line_trace_single(
        world, start, end, unreal.TraceTypeQuery.TRACE_TYPE_QUERY1, False, [], unreal.DrawDebugTrace.NONE, True
    )
    if hit is not None:
        return float(hit.to_tuple()[4].z)
    return float(fallback_z)


def upgrade_pineforest_realism(
    roi_half_x_m=28.0,
    roi_half_y_m=26.0,
    n_bushes=35,
    n_stumps=20,
    n_logs=14,
    n_poles=15,
    wind_speed=1.8,
    wind_strength=0.45,
    enable_pine_branch_collision=True,
    save_as="/Game/PineForestV4/PineForestV4_Realism",
    seed=2026,
):
    if unreal is None:
        raise RuntimeError("This script must be executed inside Unreal Engine 4 Editor Python environment.")

    rng = random.Random(int(seed))
    cur_world = unreal.EditorLevelLibrary.get_editor_world()
    cur_asset = cur_world.get_path_name().split(".")[0]
    if cur_asset != save_as:
        if not unreal.EditorAssetLibrary.does_asset_exist(save_as):
            unreal.EditorAssetLibrary.duplicate_asset(cur_asset, save_as)
        unreal.EditorLevelLibrary.load_level(save_as)
    world = unreal.EditorLevelLibrary.get_editor_world()
    all_actors = unreal.EditorLevelLibrary.get_all_level_actors()

    # 0. Remove previous RealismClutter actors if re-running idempotently
    removed = 0
    for a in list(all_actors):
        if a.actor_has_tag("RealismClutter"):
            unreal.EditorLevelLibrary.destroy_actor(a)
            removed += 1
    if removed:
        unreal.log(f"[Realism] Cleaned {removed} previous RealismClutter actors.")
        all_actors = unreal.EditorLevelLibrary.get_all_level_actors()

    ps_x, ps_y, ps_z = _get_player_start_xy(all_actors)
    unreal.log(f"[Realism] PlayerStart = ({ps_x:.1f}, {ps_y:.1f}, {ps_z:.1f}) cm")

    # 1. Enable real collision on pine saplings / foliage actors so branches are solid!
    pine_col_cnt = 0
    if enable_pine_branch_collision:
        for a in all_actors:
            nm = a.get_name().lower()
            if "pine" in nm or "sapling" in nm or "tree" in nm:
                for comp in a.get_components_by_class(unreal.StaticMeshComponent):
                    comp.set_collision_profile_name("BlockAll")
                    comp.set_collision_enabled(unreal.CollisionEnabled.QUERY_AND_PHYSICS)
                    pine_col_cnt += 1
        unreal.log(f"[Realism] Enabled BlockAll collision on {pine_col_cnt} pine StaticMeshComponents.")

    # Load basic engine primitives (always present in every UE4 project, zero external asset deps)
    mesh_sphere = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Sphere.Sphere")
    mesh_cyl = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Cylinder.Cylinder")
    mesh_cube = unreal.EditorAssetLibrary.load_asset("/Engine/BasicShapes/Cube.Cube")

    def spawn_clutter(label, mesh, x_cm, y_cm, z_cm, rot_deg, scale_xyz):
        loc = unreal.Vector(x_cm, y_cm, z_cm)
        rot = unreal.Rotator(rot_deg[0], rot_deg[1], rot_deg[2])
        act = unreal.EditorLevelLibrary.spawn_actor_from_class(unreal.StaticMeshActor, loc, rot)
        act.set_actor_label(label)
        act.tags.append("RealismClutter")
        smc = act.static_mesh_component
        smc.set_static_mesh(mesh)
        smc.set_world_scale3d(unreal.Vector(*scale_xyz))
        smc.set_collision_profile_name("BlockAll")
        smc.set_collision_enabled(unreal.CollisionEnabled.QUERY_AND_PHYSICS)
        return act

    def sample_xy_cm():
        for _ in range(100):
            dx = rng.uniform(-roi_half_x_m * 100.0, roi_half_x_m * 100.0)
            dy = rng.uniform(-roi_half_y_m * 100.0, roi_half_y_m * 100.0)
            if math.hypot(dx, dy) >= 450.0:  # keep 4.5 m clear takeoff pad
                return ps_x + dx, ps_y + dy
        return ps_x + 600.0, ps_y + 600.0

    # 2a. Volumetric low shrubs/bushes (radius 0.45..0.80 m, height 0.7..1.4 m)
    for k in range(n_bushes):
        x, y = sample_xy_cm()
        gz = _ground_z_trace(world, x, y, ps_z)
        sx = rng.uniform(0.9, 1.6)
        sy = rng.uniform(0.9, 1.6)
        sz = rng.uniform(0.7, 1.4)
        spawn_clutter(f"RealismClutter_Bush_{k:02d}", mesh_sphere, x, y, gz + 45.0 * sz, (0, rng.uniform(0, 360), 0), (sx, sy, sz))

    # 2b. Short tree stumps / rocks (height 0.4..0.85 m)
    for k in range(n_stumps):
        x, y = sample_xy_cm()
        gz = _ground_z_trace(world, x, y, ps_z)
        r = rng.uniform(0.35, 0.70)
        h = rng.uniform(0.40, 0.85)
        spawn_clutter(f"RealismClutter_Stump_{k:02d}", mesh_cyl, x, y, gz + 45.0 * h, (0, rng.uniform(0, 360), 0), (r, r, h))

    # 2c. Fallen horizontal logs (length 2.0..4.5 m, diameter 0.25..0.45 m)
    for k in range(n_logs):
        x, y = sample_xy_cm()
        gz = _ground_z_trace(world, x, y, ps_z)
        diam = rng.uniform(0.25, 0.45)
        length = rng.uniform(2.0, 4.5)
        spawn_clutter(f"RealismClutter_Log_{k:02d}", mesh_cyl, x, y, gz + 25.0 * diam, (90.0, rng.uniform(0, 360), 0.0), (diam, diam, length))

    # 2d. Thin vertical deadwood snags / vine poles (diameter 0.06..0.12 m, height 2.5..4.0 m)
    for k in range(n_poles):
        x, y = sample_xy_cm()
        gz = _ground_z_trace(world, x, y, ps_z)
        d = rng.uniform(0.06, 0.12)
        h = rng.uniform(2.5, 4.0)
        tilt = rng.uniform(-12.0, 12.0)
        spawn_clutter(f"RealismClutter_Snag_{k:02d}", mesh_cyl, x, y, gz + 50.0 * h, (tilt, rng.uniform(0, 360), 0.0), (d, d, h))

    # 3. WindDirectionalSource for realistic foliage sway
    wind = unreal.EditorLevelLibrary.spawn_actor_from_class(
        unreal.WindDirectionalSource, unreal.Vector(ps_x, ps_y, ps_z + 600.0), unreal.Rotator(0.0, 35.0, 0.0)
    )
    wind.set_actor_label("RealismClutter_ForestWind")
    wind.tags.append("RealismClutter")
    wcomp = wind.get_component_by_class(unreal.WindDirectionalSourceComponent)
    if wcomp is not None:
        wcomp.set_editor_property("strength", float(wind_strength))
        wcomp.set_editor_property("speed", float(wind_speed))

    # 4. Save the duplicated realism level (original PineForestV4.umap stays 100% untouched!)
    ok = unreal.EditorLevelLibrary.save_current_level()
    unreal.log(
        f"[Realism] DONE! Added bushes={n_bushes} stumps={n_stumps} logs={n_logs} snags={n_poles} "
        f"+ ForestWind(speed={wind_speed}, strength={wind_strength}). Saved level: {save_as} (save_ok={ok})"
    )


if __name__ == "__main__":
    upgrade_pineforest_realism()
