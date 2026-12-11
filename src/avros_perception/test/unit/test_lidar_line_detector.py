"""Unit tests for lidar_line_detector on a synthetic Ouster-like scan of flat asphalt."""

import numpy as np

from avros_perception.lidar_line_detector import (
    LineParams,
    detect_lines,
    filter_runs,
    group_extent,
    line_candidates,
    link_groups,
    ring_background,
    shape_gate,
)

SENSOR_H = 0.67
H, W = 64, 1024


def _scan(stripes=(), boxes=(), asphalt=10.0, noise=2.0, seed=0):
    """
    Organized scan of flat ground seen from SENSOR_H (sensor frame = base_link
    shifted up by SENSOR_H, no rotation).

    stripes: (y_min, y_max, reflectivity) painted bands parallel to x.
    boxes:   (x_min, x_max, y_min, y_max, height, reflectivity) solid boxes.
    """
    rng = np.random.default_rng(seed)
    elev = np.radians(np.linspace(21.05, -21.39, H))[:, None]
    az = np.linspace(0, 2 * np.pi, W, endpoint=False)[None, :]
    with np.errstate(divide="ignore"):
        r_ground = np.where(elev < 0, SENSOR_H / np.sin(-elev), np.inf)
    r = np.broadcast_to(r_ground, (H, W)).copy()
    dirs = np.stack(
        (np.cos(elev) * np.cos(az), np.cos(elev) * np.sin(az),
         np.broadcast_to(np.sin(elev), (H, W))), axis=2)
    refl = asphalt + noise * rng.standard_normal((H, W))
    # Boxes: vertical faces approximated by intersecting rays with the box volume.
    for x0, x1, y0, y1, hgt, rf in boxes:
        for rr in np.linspace(0.5, 20, 400):
            p = dirs * rr
            pz = p[..., 2] + SENSOR_H
            inside = ((p[..., 0] >= x0) & (p[..., 0] <= x1) & (p[..., 1] >= y0)
                      & (p[..., 1] <= y1) & (pz >= 0) & (pz <= hgt) & (rr < r))
            r[inside] = rr
            refl[inside] = rf
    r[~np.isfinite(r)] = 0.0  # no return
    xyz = dirs * r[..., None]
    ground_hit = (r > 0) & np.isclose(xyz[..., 2], -SENSOR_H, atol=1e-6)
    for y0, y1, rf in stripes:
        on = ground_hit & (xyz[..., 1] >= y0) & (xyz[..., 1] <= y1)
        refl[on] = rf
    t = np.eye(4)
    t[2, 3] = SENSOR_H
    return xyz, np.clip(refl, 0, 255), t


def test_background_ignores_bright_paint():
    refl = np.full((1, 200), 10.0)
    refl[0, 100:104] = 80.0
    bg = ring_background(refl, np.ones_like(refl, bool), 61, 1.5, 8)
    assert np.allclose(bg[0, 100:104], 10.0)


def test_background_nan_without_support():
    refl = np.full((1, 100), 10.0)
    ground = np.zeros_like(refl, bool)
    ground[0, :3] = True
    bg = ring_background(refl, ground, 21, 1.5, 8)
    assert np.isnan(bg).all()


def test_candidates_need_absolute_and_relative_contrast():
    bg = np.array([[10.0, 10.0, 60.0, np.nan]])
    refl = np.array([[15.0, 40.0, 90.0, 90.0]])
    m = line_candidates(refl, bg, np.ones_like(refl, bool), 20.0, 2.0, 12.0)
    assert m.tolist() == [[False, True, False, False]]


def test_filter_runs_drops_speckle_and_wide_patches():
    mask = np.zeros((1, 1024), bool)
    mask[0, 10] = True              # single point
    mask[0, 100:104] = True         # 4 points at 3 m: ~7 cm
    mask[0, 500:700] = True         # 200 points at 3 m: ~3.7 m
    out = filter_runs(mask, np.full(mask.shape, 3.0), 2, 2.5)
    assert not out[0, 10]
    assert out[0, 100:104].all()
    assert not out[0, 500:700].any()


def test_detects_painted_line_beside_robot():
    xyz, refl, t = _scan(stripes=[(1.5, 1.576, 60.0)])
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] > 20
    y = res.lines_xyz[:, 1]
    assert np.all((y > 1.45) & (y < 1.63))
    assert np.allclose(res.lines_xyz[:, 2], 0.0, atol=0.02)
    assert abs(res.plane[2]) > 0.99


def test_no_lines_on_plain_asphalt():
    xyz, refl, t = _scan()
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] == 0


def test_uniformly_bright_surface_is_not_a_line():
    xyz, refl, t = _scan(asphalt=60.0, noise=3.0)
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] == 0


def test_bright_obstacle_is_not_a_line():
    # White barrel-like box: bright but well above the ground.
    xyz, refl, t = _scan(boxes=[(3.0, 3.5, -0.3, 0.3, 1.0, 90.0)])
    res = detect_lines(xyz, refl, t, LineParams())
    near_box = (
        (res.lines_xyz[:, 0] > 2.9) & (res.lines_xyz[:, 0] < 3.6)
        & (np.abs(res.lines_xyz[:, 1]) < 0.4)
    )
    assert not near_box.any()


def test_handles_tilted_mount():
    # 3 deg pitch of the sensor: the fitted plane should absorb it.
    xyz, refl, t = _scan(stripes=[(-2.076, -2.0, 70.0)])
    a = np.radians(3.0)
    rot = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    xyz_tilted = xyz @ rot  # sensor sees the world rotated by -a
    t_tilt = t.copy()
    t_tilt[:3, :3] = rot  # base_link <- sensor undoes it
    res = detect_lines(xyz_tilted, refl, t_tilt, LineParams())
    assert res.lines_xyz.shape[0] > 20
    assert np.all(np.abs(res.lines_xyz[:, 1] + 2.04) < 0.1)


def test_rear_half_is_ignored():
    # Painted lines on both sides; one crosses in front, one only behind.
    xyz, refl, t = _scan(stripes=[(1.5, 1.576, 60.0)])
    behind = (xyz[..., 0] < 0)
    refl_rear = refl.copy()
    refl_rear[~behind] = 10.0          # paint only behind the robot
    res = detect_lines(xyz, refl_rear, t, LineParams())
    assert res.lines_xyz.shape[0] == 0
    assert np.all(res.ground_xyz[:, 0] >= -1e-6)
    res360 = detect_lines(xyz, refl_rear, t, LineParams(fov_deg=360.0))
    assert res360.lines_xyz.shape[0] > 10


def test_points_within_10_inches_are_ignored():
    # Footprint box shrunk away so only the range gate can remove these points.
    no_body = dict(footprint_x_min=0.0, footprint_x_max=0.0,
                   footprint_y_min=0.0, footprint_y_max=0.0, ground_tolerance=10.0)
    xyz, refl, t = _scan()
    xyz = xyz.copy()
    xyz[63, :10] = [0.20, 0.0, -0.10]   # 0.224 m from the sensor -> dropped
    xyz[63, 10:20] = [0.25, 0.0, -0.10]  # 0.269 m -> kept
    res = detect_lines(xyz, refl, t, LineParams(**no_body))
    near_x = res.ground_xyz[np.isclose(res.ground_xyz[:, 2], 0.57), 0]
    assert not np.isclose(near_x, 0.20).any()
    assert np.isclose(near_x, 0.25).sum() == 10


# ---- shape gate (long + thin across rings) ----------------------------------


def _paint(xyz, refl, x0, x1, y0, y1, value):
    """Paint the ground hits inside an x/y box (base_link = sensor x/y here)."""
    ground = np.isclose(xyz[..., 2], -SENSOR_H, atol=1e-6)
    on = (ground & (xyz[..., 0] >= x0) & (xyz[..., 0] <= x1)
          & (xyz[..., 1] >= y0) & (xyz[..., 1] <= y1))
    out = refl.copy()
    out[on] = value
    return out


def test_link_groups_separates_far_clusters():
    xy = np.array([[0.0, 0.0], [0.1, 0.0], [0.2, 0.0], [5.0, 5.0], [5.1, 5.0]])
    labels = link_groups(xy, np.full(5, 0.15))
    assert labels[0] == labels[1] == labels[2]
    assert labels[3] == labels[4]
    assert labels[0] != labels[3]


def test_group_extent_of_a_diagonal_line():
    t = np.linspace(0, 1, 20)
    xy = np.c_[t, t] / np.sqrt(2)  # 1 m long at 45 deg
    length, width = group_extent(xy)
    assert abs(length - 1.0) < 1e-6
    assert width < 1e-6


def test_shape_gate_keeps_line_drops_speckle_and_blob():
    line = np.c_[np.linspace(3, 4, 6), np.full(6, 1.5)]          # 1 m long
    speck = np.array([[3.0, -2.0], [3.05, -2.0]])                  # 5 cm
    gx, gy = np.meshgrid(np.linspace(5, 5.6, 4), np.linspace(-0.3, 0.3, 4))
    blob = np.c_[gx.ravel(), gy.ravel()]                           # 0.6 x 0.6 m
    xy = np.vstack([line, speck, blob])
    keep = shape_gate(xy, 0.62, np.zeros(2), 0.5, 0.3, 0.15, 1.5, 0.7)
    assert keep[:6].all()
    assert not keep[6:].any()


def test_shape_gate_off_keeps_everything():
    xy = np.array([[3.0, -2.0], [3.05, -2.0]])
    assert shape_gate(xy, 0.62, np.zeros(2), 0.0, 0.3, 0.15, 1.5, 0.7).all()


def test_forward_line_survives_to_long_range():
    # Successive rings hit a line running away from the robot far apart;
    # the range-aware link must still join them into one long group.
    xyz, refl, t = _scan(stripes=[(1.5, 1.576, 60.0)])
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz[:, 0].max() > 6.0


def test_crossing_line_in_front_is_kept():
    xyz, refl, t = _scan()
    refl = _paint(xyz, refl, 4.0, 4.076, -3.0, 3.0, 60.0)
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] > 10
    assert np.all(np.abs(res.lines_xyz[:, 0] - 4.04) < 0.15)


def test_isolated_bright_spots_are_not_lines():
    xyz, refl, t = _scan()
    for x, y in [(3.0, -1.0), (4.0, 2.0), (5.5, 0.5), (2.5, 3.0)]:
        refl = _paint(xyz, refl, x, x + 0.08, y, y + 0.08, 80.0)
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] == 0
    # ...and they really were candidates before the shape gate:
    res_off = detect_lines(xyz, refl, t, LineParams(min_line_length_m=0.0))
    assert res_off.lines_xyz.shape[0] > 0


def test_bright_blob_seen_by_several_rings_is_not_a_line():
    # 0.5 m wide, 0.8 m deep: three rings cross it. Each ring alone gives a
    # thin arc (indistinguishable from a crossing line), but grouped across
    # rings it is as wide as it is deep, so the gate drops it.
    xyz, refl, t = _scan()
    refl = _paint(xyz, refl, 3.0, 3.8, -0.25, 0.25, 80.0)
    off = detect_lines(xyz, refl, t, LineParams(min_line_length_m=0.0))
    rings = np.unique(np.round(np.hypot(off.lines_xyz[:, 0], off.lines_xyz[:, 1]), 1))
    assert rings.size >= 2  # really seen by more than one ring
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] == 0


# ---- flatness (bumps are not paint) ------------------------------------------


def test_local_height_ignores_rows_without_ground():
    from avros_perception.lidar_line_detector import local_height
    dist = np.zeros((5, 100))
    dist[2, 40:45] = 0.07              # a raised strip in one ring
    ground = np.ones_like(dist, bool)
    loc = local_height(dist, ground, 61, 2)
    assert np.all(np.abs(loc[2, 40:45]) < 0.01)  # neighbourhood is mostly flat
    assert np.isnan(local_height(dist, np.zeros_like(ground), 61, 2)).all()


def test_bright_speed_bump_is_not_a_line():
    # 6 cm high, 20 cm deep, 4 m wide bump crossing in front: inside the 8 cm
    # ground tolerance and line-shaped, so only the flatness check can drop it.
    xyz, refl, t = _scan(boxes=[(4.0, 4.2, -2.0, 2.0, 0.06, 60.0)])
    off = detect_lines(xyz, refl, t, LineParams(flat_tolerance_m=0.0))
    assert off.lines_xyz.shape[0] > 0          # would have been a false line
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] == 0


def test_flush_paint_next_to_a_bump_still_detected():
    xyz, refl, t = _scan(stripes=[(1.5, 1.576, 60.0)],
                         boxes=[(4.0, 4.2, -1.0, 0.5, 0.06, 10.0)])
    res = detect_lines(xyz, refl, t, LineParams())
    assert res.lines_xyz.shape[0] > 20
    assert np.all(np.abs(res.lines_xyz[:, 1] - 1.54) < 0.1)
