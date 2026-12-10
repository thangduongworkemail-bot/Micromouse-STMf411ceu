#!/usr/bin/env python3
"""
curve_geom_design.py - Step 1: 2D Geometric Design, Optimization & Clearance Audit
for the 7 MODE 2 Smooth & Diagonal Curves (CurveSpec_t).

Strict scope: tools/ only. Does NOT modify any firmware files in Core/.
Consistent with Core/Inc/pid.h and Core/Src/pid.c:
  - dir = +1 : Left turn (CCW, positive dtheta)
  - dir = -1 : Right turn (CW, mirror symmetric)
  - C^2 curvature profile: Sin^2 (L_t) -> Const Arc (L_c >= 0) -> Cos^2 (L_t)
    (reduces to pid.c pure sin^2 when L_c = 0, L_arc = 2 * L_t).

Outputs:
  1. Formatted terminal summary table
  2. tools/curve_geom_7curves.png (2x4 grid: 7 curves + 1 chained diagonal demo)
  3. tools/curve_specs_preview.h  (C struct + verified curve_specs[] table)
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Dict, List, Tuple

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MplPolygon, Rectangle
from matplotlib.collections import PatchCollection

# ==============================================================================
# 1. PHYSICAL & DYNAMIC PARAMETERS (edit here if re-measured with calipers)
# ==============================================================================
CELL_MM: float = 180.0
HALF_CELL_MM: float = 0.5 * CELL_MM           # 90.0 mm
DIAG_STEP_MM: float = CELL_MM / math.sqrt(2.0)  # 127.2792206 mm
WALL_MM: float = 12.0
HALF_WALL_MM: float = 0.5 * WALL_MM           # 6.0 mm

# Micromouse body (wheel axle = origin (0, 0), +X = nose forward, +Y = left)
TRACK_WIDTH_MM: float = 76.0
HALF_TRACK_MM: float = 0.5 * TRACK_WIDTH_MM   # 38.0 mm
ROBOT_W_MM: float = 80.0
HALF_W_MM: float = 0.5 * ROBOT_W_MM           # 40.0 mm
X_REAR_MM: float = -30.0
X_FRONT_MM: float = 70.0
ROBOT_L_MM: float = X_FRONT_MM - X_REAR_MM    # 100.0 mm

# MPROF_RUN dynamic limits
A_LAT_MAX: float = 3600.0                     # mm/s^2 (safe < ~4500 grip limit)
V_WHEEL_MAX: float = 2000.0                   # mm/s   (outer wheel max)
A_WHEEL_DIFF_MAX: float = 3500.0              # mm/s^2 (curvature-rate wheel accel)
R_MIN_REQ: float = 42.0                       # mm (> 38 mm half-track, avoid stiction)
CLEAR_NOM_TARGET: float = 12.0                # mm nominal clearance target

# Numerical integration step (<= 0.25 mm)
RK4_DS_MAX: float = 0.25

# Perturbation grid for sensitivity check
PERTURB_LAT_MM = (-5.0, 0.0, 5.0)
PERTURB_HDG_DEG = (-2.0, 0.0, 2.0)


# ==============================================================================
# 2. C^2 CURVATURE MODEL (Sin^2 - Const Arc - Sin^2) + RK4 INTEGRATOR
# ==============================================================================
def kappa_profile(s: float, l_t: float, l_c: float, k_max: float) -> float:
    """C^2 curvature kappa(s) along arc length s in [0, 2*l_t + l_c]."""
    l_arc = 2.0 * l_t + l_c
    if s <= 0.0 or s >= l_arc:
        return 0.0
    if s < l_t:
        sn = math.sin(0.5 * math.pi * s / l_t)
        return k_max * sn * sn
    if s < l_t + l_c:
        return k_max
    u = (s - l_t - l_c) / l_t
    cs = math.cos(0.5 * math.pi * u)
    return k_max * cs * cs


def theta_profile(s: float, l_t: float, l_c: float, k_max: float, dir_sign: float = 1.0) -> float:
    """Exact analytic integral of dir_sign * kappa(s) from 0 to s."""
    l_arc = 2.0 * l_t + l_c
    if s <= 0.0:
        return 0.0
    if s >= l_arc:
        return dir_sign * k_max * (l_t + l_c)
    if s < l_t:
        # int_0^s sin^2(pi*u/(2*L_t)) du = 0.5*s - (L_t/(2*pi)) * sin(pi*s/L_t)
        val = k_max * (0.5 * s - (l_t / (2.0 * math.pi)) * math.sin(math.pi * s / l_t))
    elif s < l_t + l_c:
        val = k_max * (0.5 * l_t + (s - l_t))
    else:
        s2 = s - l_t - l_c
        # int_0^s2 cos^2(pi*u/(2*L_t)) du = 0.5*s2 + (L_t/(2*pi)) * sin(pi*s2/L_t)
        val = k_max * (0.5 * l_t + l_c + 0.5 * s2 + (l_t / (2.0 * math.pi)) * math.sin(math.pi * s2 / l_t))
    return dir_sign * val


def theta_profile_vec(s: np.ndarray, l_t: float, l_c: float, k_max: float, dir_sign: float = 1.0) -> np.ndarray:
    """Vectorized exact analytic integral of dir_sign * kappa(s) from 0 to s."""
    l_arc = 2.0 * l_t + l_c
    val = np.empty_like(s, dtype=np.float64)
    m0 = s <= 0.0
    m1 = (s > 0.0) & (s < l_t)
    m2 = (s >= l_t) & (s < l_t + l_c)
    m3 = (s >= l_t + l_c) & (s < l_arc)
    m4 = s >= l_arc
    val[m0] = 0.0
    if np.any(m1):
        s1 = s[m1]
        val[m1] = k_max * (0.5 * s1 - (l_t / (2.0 * math.pi)) * np.sin(math.pi * s1 / l_t))
    if np.any(m2):
        val[m2] = k_max * (0.5 * l_t + (s[m2] - l_t))
    if np.any(m3):
        s2 = s[m3] - l_t - l_c
        val[m3] = k_max * (0.5 * l_t + l_c + 0.5 * s2 + (l_t / (2.0 * math.pi)) * np.sin(math.pi * s2 / l_t))
    val[m4] = k_max * (l_t + l_c)
    return dir_sign * val


def integrate_arc_rk4(
    l_t: float,
    l_c: float,
    dtheta_rad: float,
    theta0: float = 0.0,
    dir_sign: float = 1.0,
    ds_max: float = RK4_DS_MAX,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Vectorized RK4 (Simpson's 4th-order) integration of arc from (0, 0, theta0) over [0, 2*l_t + l_c]
    with ds <= ds_max (<= 0.25 mm for final evaluation). Zero heading drift (analytic theta(s)).
    """
    l_arc = 2.0 * l_t + l_c
    k_max = dtheta_rad / (l_t + l_c)
    n_steps = max(4, int(math.ceil(l_arc / ds_max)))
    ds = l_arc / n_steps

    s_half = np.linspace(0.0, l_arc, 2 * n_steps + 1)
    th_half = theta0 + theta_profile_vec(s_half, l_t, l_c, k_max, dir_sign)
    c_half = np.cos(th_half)
    s_sin = np.sin(th_half)

    dx = (ds / 6.0) * (c_half[0:-2:2] + 4.0 * c_half[1:-1:2] + c_half[2::2])
    dy = (ds / 6.0) * (s_sin[0:-2:2] + 4.0 * s_sin[1:-1:2] + s_sin[2::2])

    x_arr = np.empty(n_steps + 1, dtype=np.float64)
    y_arr = np.empty(n_steps + 1, dtype=np.float64)
    x_arr[0] = 0.0
    y_arr[0] = 0.0
    np.cumsum(dx, out=x_arr[1:])
    np.cumsum(dy, out=y_arr[1:])

    return s_half[::2], x_arr, y_arr, th_half[::2]


def solve_pre_post(
    p0: Tuple[float, float],
    theta0: float,
    p1: Tuple[float, float],
    theta1: float,
    l_t: float,
    l_c: float,
    pre_for_180: float = 0.0,
) -> Tuple[float, float, float, float, float]:
    """
    Solve exact (pre_mm, post_mm, l_t_eff, l_c_eff, end_err_mm).
    For dtheta != 180 deg: linear 2x2 solve for (pre, post).
    For dtheta == 180 deg: scale (l_t, l_c) so perpendicular displacement matches |p1 - p0|_perp,
                           then pre = post = pre_for_180 (exact closure < 1e-12 mm).
    """
    dtheta = theta1 - theta0
    sin_dt = math.sin(dtheta)

    if abs(sin_dt) < 1e-9:
        # 180 deg U-turn: scale arc so cross-track displacement == required channel separation
        _, x_a, y_a, _ = integrate_arc_rk4(l_t, l_c, abs(dtheta), theta0=theta0, dir_sign=1.0 if dtheta > 0 else -1.0)
        dx_a, dy_a = float(x_a[-1]), float(y_a[-1])
        # Normal to entry heading (+90 deg CCW)
        nx, ny = -math.sin(theta0), math.cos(theta0)
        req_perp = (p1[0] - p0[0]) * nx + (p1[1] - p0[1]) * ny
        arc_perp = dx_a * nx + dy_a * ny
        scale = req_perp / arc_perp
        l_t_eff = l_t * scale
        l_c_eff = l_c * scale
        _, x_a2, y_a2, _ = integrate_arc_rk4(l_t_eff, l_c_eff, abs(dtheta), theta0=theta0, dir_sign=1.0 if dtheta > 0 else -1.0)
        dx_a2, dy_a2 = float(x_a2[-1]), float(y_a2[-1])
        ux0, uy0 = math.cos(theta0), math.sin(theta0)
        # Along-entry displacement: (pre - post) + arc_along = req_along
        req_along = (p1[0] - p0[0]) * ux0 + (p1[1] - p0[1]) * uy0
        arc_along = dx_a2 * ux0 + dy_a2 * uy0
        pre_mm = pre_for_180
        post_mm = pre_mm + arc_along - req_along
        ex = p0[0] + pre_mm * ux0 + dx_a2 + post_mm * math.cos(theta1) - p1[0]
        ey = p0[1] + pre_mm * uy0 + dy_a2 + post_mm * math.sin(theta1) - p1[1]
        return pre_mm, post_mm, l_t_eff, l_c_eff, math.hypot(ex, ey)

    _, x_a, y_a, _ = integrate_arc_rk4(l_t, l_c, abs(dtheta), theta0=theta0, dir_sign=1.0 if dtheta > 0 else -1.0)
    rx = p1[0] - p0[0] - float(x_a[-1])
    ry = p1[1] - p0[1] - float(y_a[-1])
    c0, s0 = math.cos(theta0), math.sin(theta0)
    c1, s1 = math.cos(theta1), math.sin(theta1)
    pre_mm = (rx * s1 - ry * c1) / sin_dt
    post_mm = (c0 * ry - s0 * rx) / sin_dt
    ex = p0[0] + pre_mm * c0 + float(x_a[-1]) + post_mm * c1 - p1[0]
    ey = p0[1] + pre_mm * s0 + float(y_a[-1]) + post_mm * s1 - p1[1]
    return pre_mm, post_mm, l_t, l_c, math.hypot(ex, ey)


def build_full_trajectory(
    p0: Tuple[float, float],
    theta0: float,
    theta1: float,
    pre_mm: float,
    l_t: float,
    l_c: float,
    post_mm: float,
    ds_max: float = RK4_DS_MAX,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Build full trajectory arrays (x, y, th, seg_id) where seg_id:
      0 = pre, 1 = L_t entry, 2 = L_c const, 3 = L_t exit, 4 = post
    """
    dtheta = theta1 - theta0
    dir_sign = 1.0 if dtheta >= 0.0 else -1.0
    xs: List[np.ndarray] = []
    ys: List[np.ndarray] = []
    ths: List[np.ndarray] = []
    segs: List[np.ndarray] = []

    c0, s0 = math.cos(theta0), math.sin(theta0)
    c1, s1 = math.cos(theta1), math.sin(theta1)

    # Pre straight
    if pre_mm > 1e-6:
        n_pre = max(2, int(math.ceil(pre_mm / ds_max)))
        sp = np.linspace(0.0, pre_mm, n_pre, endpoint=False)
        xs.append(p0[0] + sp * c0)
        ys.append(p0[1] + sp * s0)
        ths.append(np.full_like(sp, theta0))
        segs.append(np.zeros_like(sp, dtype=np.int32))

    # Arc
    ax0 = p0[0] + pre_mm * c0
    ay0 = p0[1] + pre_mm * s0
    s_arc, xa, ya, tha = integrate_arc_rk4(l_t, l_c, abs(dtheta), theta0=theta0, dir_sign=dir_sign, ds_max=ds_max)
    seg_a = np.where(s_arc < l_t, 1, np.where(s_arc < l_t + l_c, 2, 3)).astype(np.int32)
    if post_mm > 1e-6:
        xs.append(ax0 + xa[:-1])
        ys.append(ay0 + ya[:-1])
        ths.append(tha[:-1])
        segs.append(seg_a[:-1])
    else:
        xs.append(ax0 + xa)
        ys.append(ay0 + ya)
        ths.append(tha)
        segs.append(seg_a)

    # Post straight
    if post_mm > 1e-6:
        px0 = ax0 + float(xa[-1])
        py0 = ay0 + float(ya[-1])
        n_post = max(2, int(math.ceil(post_mm / ds_max)))
        sq = np.linspace(0.0, post_mm, n_post + 1)
        xs.append(px0 + sq * c1)
        ys.append(py0 + sq * s1)
        ths.append(np.full_like(sq, theta1))
        segs.append(np.full_like(sq, 4, dtype=np.int32))

    return np.concatenate(xs), np.concatenate(ys), np.concatenate(ths), np.concatenate(segs)


# ==============================================================================
# 3. EXACT 2D POLYGON (ROBOT 100x80 mm) TO OBSTACLE (AABB) CLEARANCE
# ==============================================================================
# Local corners of robot rectangle: front=+70, rear=-30, left=+40, right=-40
ROBOT_LOCAL_CORNERS = np.array([
    [X_FRONT_MM,  HALF_W_MM],
    [X_FRONT_MM, -HALF_W_MM],
    [X_REAR_MM,  -HALF_W_MM],
    [X_REAR_MM,   HALF_W_MM],
], dtype=np.float64)


def robot_world_corners(x: float, y: float, th: float) -> np.ndarray:
    c, s = math.cos(th), math.sin(th)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return ROBOT_LOCAL_CORNERS @ rot.T + np.array([x, y])


def rect_to_aabb_distance_batch(
    xs: np.ndarray,
    ys: np.ndarray,
    ths: np.ndarray,
    obs_aabbs: np.ndarray,
) -> Tuple[float, int, int, np.ndarray, np.ndarray]:
    """
    Exact minimum Euclidean distance between the 100x80 mm rotated robot rectangle
    at every trajectory sample (xs, ys, ths) and all axis-aligned obstacles
    obs_aabbs (M, 4) = [xmin, ymin, xmax, ymax].

    Returns:
      min_dist_mm (negative if overlapping), best_pose_idx, best_obs_idx,
      pt_robot (2,), pt_obs (2,).
    """
    if len(obs_aabbs) == 0:
        return 999.0, 0, 0, np.zeros(2), np.zeros(2)

    n = len(xs)
    m = len(obs_aabbs)
    c = np.cos(ths)  # (N,)
    s = np.sin(ths)  # (N,)

    # 4 robot corners in world frame: (N, 4, 2)
    lcx = ROBOT_LOCAL_CORNERS[:, 0][None, :]  # (1, 4)
    lcy = ROBOT_LOCAL_CORNERS[:, 1][None, :]  # (1, 4)
    rcx = xs[:, None] + lcx * c[:, None] - lcy * s[:, None]  # (N, 4)
    rcy = ys[:, None] + lcx * s[:, None] + lcy * c[:, None]  # (N, 4)

    # Robot world AABB for fast SAT axes X, Y: (N,)
    rx_min = rcx.min(axis=1)
    rx_max = rcx.max(axis=1)
    ry_min = rcy.min(axis=1)
    ry_max = rcy.max(axis=1)

    ox_min = obs_aabbs[:, 0]  # (M,)
    oy_min = obs_aabbs[:, 1]
    ox_max = obs_aabbs[:, 2]
    oy_max = obs_aabbs[:, 3]

    # Obstacle 4 corners: (M, 4, 2)
    ocx = np.stack([ox_min, ox_max, ox_max, ox_min], axis=1)  # (M, 4)
    ocy = np.stack([oy_min, oy_min, oy_max, oy_max], axis=1)  # (M, 4)

    best_dist = 1e9
    best_i = 0
    best_j = 0

    # Loop over M obstacles (typically 6-14 rectangles -> extremely fast vectorized over N)
    for j in range(m):
        # 1. Check SAT separation on world X, Y axes
        sep_x = np.maximum(ox_min[j] - rx_max, rx_min - ox_max[j])
        sep_y = np.maximum(oy_min[j] - ry_max, ry_min - oy_max[j])

        # 2. Transform obstacle 4 corners into robot local frame: (N, 4)
        dx = ocx[j][None, :] - xs[:, None]
        dy = ocy[j][None, :] - ys[:, None]
        lx = dx * c[:, None] + dy * s[:, None]
        ly = -dx * s[:, None] + dy * c[:, None]

        sep_lx = np.maximum(X_REAR_MM - lx.max(axis=1), lx.min(axis=1) - X_FRONT_MM)
        sep_ly = np.maximum(-HALF_W_MM - ly.max(axis=1), ly.min(axis=1) - HALF_W_MM)

        max_sep = np.maximum(np.maximum(sep_x, sep_y), np.maximum(sep_lx, sep_ly))

        # Exact distance for disjoint pairs (max_sep > 0):
        # min(dist(robot corners -> obs AABB), dist(obs corners -> robot local AABB))
        # (a) robot corners to obs j AABB: (N, 4)
        qx = np.clip(rcx, ox_min[j], ox_max[j])
        qy = np.clip(rcy, oy_min[j], oy_max[j])
        d1 = np.hypot(rcx - qx, rcy - qy).min(axis=1)

        # (b) obs j corners to robot local AABB: (N, 4)
        plx = np.clip(lx, X_REAR_MM, X_FRONT_MM)
        ply = np.clip(ly, -HALF_W_MM, HALF_W_MM)
        d2 = np.hypot(lx - plx, ly - ply).min(axis=1)

        dist_j = np.where(max_sep <= 0.0, max_sep, np.minimum(d1, d2))
        idx = int(np.argmin(dist_j))
        dj = float(dist_j[idx])
        if dj < best_dist:
            best_dist = dj
            best_i = idx
            best_j = j

    # Recompute exact closest point pair at (best_i, best_j) for plotting the red arrow
    i, j = best_i, best_j
    ci, si = math.cos(ths[i]), math.sin(ths[i])
    rc = robot_world_corners(xs[i], ys[i], ths[i])  # (4, 2)
    pt_r = rc[0].copy()
    pt_o = np.array([ox_min[j], oy_min[j]], dtype=np.float64)
    best_p = 1e9
    for k in range(4):
        qx = min(max(rc[k, 0], ox_min[j]), ox_max[j])
        qy = min(max(rc[k, 1], oy_min[j]), oy_max[j])
        d = math.hypot(rc[k, 0] - qx, rc[k, 1] - qy)
        if d < best_p:
            best_p = d
            pt_r = rc[k].copy()
            pt_o = np.array([qx, qy], dtype=np.float64)
    for k in range(4):
        oxk, oyk = ocx[j, k], ocy[j, k]
        dxk, dyk = oxk - xs[i], oyk - ys[i]
        lxk = dxk * ci + dyk * si
        lyk = -dxk * si + dyk * ci
        plx = min(max(lxk, X_REAR_MM), X_FRONT_MM)
        ply = min(max(lyk, -HALF_W_MM), HALF_W_MM)
        d = math.hypot(lxk - plx, lyk - ply)
        if d < best_p:
            best_p = d
            pt_r = np.array([xs[i] + plx * ci - ply * si, ys[i] + plx * si + ply * ci], dtype=np.float64)
            pt_o = np.array([oxk, oyk], dtype=np.float64)

    return best_dist, best_i, best_j, pt_r, pt_o


# ==============================================================================
# 4. WORST-CASE MAZE WALLS & POSTS BUILDER FOR EACH OF THE 7 CURVES
# ==============================================================================
def wall_h(col: int, row: int) -> List[float]:
    """Horizontal wall segment along y = row*CELL from x = col*CELL to (col+1)*CELL."""
    return [col * CELL_MM - HALF_WALL_MM, row * CELL_MM - HALF_WALL_MM,
            (col + 1) * CELL_MM + HALF_WALL_MM, row * CELL_MM + HALF_WALL_MM]


def wall_v(col: int, row: int) -> List[float]:
    """Vertical wall segment along x = col*CELL from y = row*CELL to (row+1)*CELL."""
    return [col * CELL_MM - HALF_WALL_MM, row * CELL_MM - HALF_WALL_MM,
            col * CELL_MM + HALF_WALL_MM, (row + 1) * CELL_MM + HALF_WALL_MM]


def post_at(col: int, row: int) -> List[float]:
    """12x12 mm corner post centered at grid intersection (col*CELL, row*CELL)."""
    return [col * CELL_MM - HALF_WALL_MM, row * CELL_MM - HALF_WALL_MM,
            col * CELL_MM + HALF_WALL_MM, row * CELL_MM + HALF_WALL_MM]


@dataclass
class CurveTask:
    name: str
    enum_name: str
    angle_deg: float
    p0: Tuple[float, float]
    theta0_deg: float
    p1: Tuple[float, float]
    theta1_deg: float
    walls: List[List[float]]       # Worst-case valid walls
    posts: List[Tuple[int, int]]   # Grid posts around the turn
    view_xlim: Tuple[float, float]
    view_ylim: Tuple[float, float]


def make_curve_tasks() -> List[CurveTask]:
    """
    Canonical Edge-Midpoint definitions & worst-case valid walls for all 7 left turns (+1).
    Every anchor lies strictly at a cell edge midpoint:
      - Vertical edge midpoint:   (i*180, j*180 + 90)
      - Horizontal edge midpoint: (i*180 + 90, j*180)
    """
    tasks: List[CurveTask] = [
        # 1. CURVE_SS90: Straight (0 deg) -> Straight (+90 deg) in cell (0,0)
        CurveTask(
            name="SS90",
            enum_name="CURVE_SS90",
            angle_deg=90.0,
            p0=(0.0, 90.0),
            theta0_deg=0.0,
            p1=(90.0, 180.0),
            theta1_deg=90.0,
            walls=[
                wall_h(-1, 0), wall_h(-1, 1),   # Entry corridor (-1,0) S & N walls
                wall_h(0, 0),  wall_v(1, 0),    # Corner cell (0,0) S & E (front) walls
                wall_v(0, 1),  wall_v(1, 1),    # Exit corridor (0,1) W & E walls
            ],
            posts=[(-1, 0), (-1, 1), (0, 0), (0, 1), (1, 0), (1, 1), (0, 2), (1, 2)],
            view_xlim=(-90.0, 220.0),
            view_ylim=(-40.0, 270.0),
        ),
        # 2. CURVE_SS180: Straight (0 deg) -> Straight (+180 deg) across cells (0,0) & (0,1)
        CurveTask(
            name="SS180",
            enum_name="CURVE_SS180",
            angle_deg=180.0,
            p0=(0.0, 90.0),
            theta0_deg=0.0,
            p1=(0.0, 270.0),
            theta1_deg=180.0,
            walls=[
                wall_h(-1, 0), wall_h(-1, 1), wall_h(-1, 2),  # Dividing wall & outer corridor walls
                wall_h(0, 0),  wall_v(1, 0),                  # Cell (0,0) S & E walls
                wall_v(1, 1),  wall_h(0, 2),                  # Cell (0,1) E & N walls
            ],
            posts=[(-1, 0), (-1, 1), (-1, 2), (0, 0), (0, 1), (0, 2), (1, 0), (1, 1), (1, 2)],
            view_xlim=(-90.0, 230.0),
            view_ylim=(-30.0, 390.0),
        ),
        # 3. CURVE_SD45: Straight (0 deg) -> Diagonal (+45 deg) across (0,0) -> (1,0)
        CurveTask(
            name="SD45",
            enum_name="CURVE_SD45",
            angle_deg=45.0,
            p0=(0.0, 90.0),
            theta0_deg=0.0,
            p1=(270.0, 180.0),
            theta1_deg=45.0,
            walls=[
                wall_h(0, 0), wall_h(0, 1),     # Cell (0,0) S & N walls (robot clears N wall before turning)
                wall_h(1, 0), wall_v(2, 0),     # Cell (1,0) S & E walls
                wall_v(1, 1), wall_h(1, 2),     # Cell (1,1) W & N walls (next diagonal cell)
            ],
            posts=[(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1), (1, 2), (2, 2)],
            view_xlim=(-40.0, 390.0),
            view_ylim=(-30.0, 310.0),
        ),
        # 4. CURVE_DS45: Diagonal (+45 deg) -> Straight (+90 deg) across (1,0) -> (1,1)
        CurveTask(
            name="DS45",
            enum_name="CURVE_DS45",
            angle_deg=45.0,
            p0=(180.0, 90.0),
            theta0_deg=45.0,
            p1=(270.0, 360.0),
            theta1_deg=90.0,
            walls=[
                wall_h(0, 1), wall_h(1, 0), wall_v(2, 0),  # Entry diagonal surroundings
                wall_v(1, 1), wall_v(2, 1),                # Exit straight cell (1,1) W & E walls
                wall_v(1, 2), wall_v(2, 2),                # Continuation corridor (1,2)
            ],
            posts=[(0, 1), (1, 0), (1, 1), (2, 0), (2, 1), (1, 2), (2, 2)],
            view_xlim=(80.0, 400.0),
            view_ylim=(-20.0, 410.0),
        ),
        # 5. CURVE_SD135: Straight (0 deg) -> Diagonal (+135 deg), 2-cell standard anchor:
        #    West edge of (0,0) = (0, 90) -> West edge of (0,1) = (0, 270)
        CurveTask(
            name="SD135",
            enum_name="CURVE_SD135",
            angle_deg=135.0,
            p0=(0.0, 90.0),
            theta0_deg=0.0,
            p1=(0.0, 270.0),
            theta1_deg=135.0,
            walls=[
                wall_h(-1, 0), wall_h(-1, 1),   # Entry corridor (-1,0) S & N (dividing) walls
                wall_h(0, 0),  wall_v(1, 0),    # Cell (0,0) S & E (front) walls
                wall_v(1, 1),  wall_h(0, 2),    # Cell (0,1) E & N walls
                wall_h(-1, 3),                  # Next diagonal cell (-1,1) upper boundary
            ],
            posts=[(-1, 0), (-1, 1), (-1, 2), (0, 0), (0, 1), (0, 2), (1, 0), (1, 1), (1, 2)],
            view_xlim=(-90.0, 230.0),
            view_ylim=(-30.0, 390.0),
        ),
        # 6. CURVE_DS135: Diagonal (+45 deg) -> Straight (+180 deg), exact mirror of SD135:
        #    West edge of (0,-1) = (0, -90) -> West edge of (0,0) = (0, 90)
        CurveTask(
            name="DS135",
            enum_name="CURVE_DS135",
            angle_deg=135.0,
            p0=(0.0, -90.0),
            theta0_deg=45.0,
            p1=(0.0, 90.0),
            theta1_deg=180.0,
            walls=[
                wall_h(0, -1), wall_v(1, -1),   # Entry diagonal cell (0,-1) S & E walls
                wall_v(1, 0),  wall_h(0, 1),    # Cell (0,0) E & N walls
                wall_h(-1, 0), wall_h(-1, 1),   # Exit straight corridor (-1,0) S (dividing) & N walls
            ],
            posts=[(-1, -1), (-1, 0), (-1, 1), (0, -1), (1, -1), (0, 0), (1, 0), (0, 1), (1, 1)],
            view_xlim=(-110.0, 230.0),
            view_ylim=(-200.0, 220.0),
        ),
        # 7. CURVE_DD90: Diagonal (+45 deg) -> Diagonal (+135 deg), 1-cell standard anchor (...R, L + L, R...):
        #    West edge of (0,-1) = (0, -90) -> South edge of (0,0) = (90, 0) -> West edge of (0,0) = (0, 90)
        #    Wraps around inner post (0, 0); cells traversed: (0,-1) -> (0,0) -> (-1,0)
        CurveTask(
            name="DD90",
            enum_name="CURVE_DD90",
            angle_deg=90.0,
            p0=(0.0, -90.0),
            theta0_deg=45.0,
            p1=(0.0, 90.0),
            theta1_deg=135.0,
            walls=[
                wall_h(0, -1), wall_v(1, -1),   # Entry diagonal cell (0,-1) S & E walls
                wall_v(1, 0),  wall_h(0, 1),    # Corner cell (0,0) E & N walls (both closed!)
                wall_v(-1, 0), wall_h(-1, -1),  # Exit diagonal cell (-1,0) W & S walls
            ],
            posts=[(-1, -1), (-1, 0), (-1, 1), (0, -1), (1, -1), (0, 0), (1, 0), (0, 1), (1, 1)],
            view_xlim=(-120.0, 220.0),
            view_ylim=(-200.0, 220.0),
        ),
    ]
    return tasks


def task_obstacles(task: CurveTask) -> np.ndarray:
    rects = list(task.walls) + [post_at(c, r) for (c, r) in task.posts]
    return np.array(rects, dtype=np.float64)


# ==============================================================================
# 5. DYNAMICS & OPTIMIZATION
# ==============================================================================
@dataclass
class CurveResult:
    task: CurveTask
    r_min: float
    l_t: float
    l_c: float
    l_arc: float
    pre_mm: float
    post_mm: float
    end_err_mm: float
    v_turn: float
    v_in: float
    v_out: float
    t_ms: float
    clear_nom: float
    clear_perturb: float
    bottleneck: str
    status: str
    # Plotting data (nominal)
    xs: np.ndarray
    ys: np.ndarray
    ths: np.ndarray
    segs: np.ndarray
    min_idx: int
    pt_robot: np.ndarray
    pt_obs: np.ndarray


def compute_dynamics(r_min: float, l_t: float, l_c: float, pre_mm: float, post_mm: float) -> Tuple[float, float, float, float, str]:
    """Compute max constant turn speed v_turn subject to A_LAT, V_WHEEL, A_WHEEL_DIFF."""
    k_max = 1.0 / r_min
    dk_max = (0.5 * math.pi * k_max) / l_t  # max |dkappa/ds| on Sin^2 ramps

    v_lat = math.sqrt(A_LAT_MAX / k_max)
    v_whl = V_WHEEL_MAX / (1.0 + k_max * HALF_TRACK_MM)
    v_dif = math.sqrt(A_WHEEL_DIFF_MAX / (dk_max * HALF_TRACK_MM))

    candidates = [
        (v_lat, "A_LAT"),
        (v_whl, "V_WHEEL"),
        (v_dif, "A_WDIFF"),
    ]
    v_turn, bottleneck = min(candidates, key=lambda t: t[0])
    v_in = v_turn * (1.0 - k_max * HALF_TRACK_MM)
    v_out = v_turn * (1.0 + k_max * HALF_TRACK_MM)
    l_total = pre_mm + (2.0 * l_t + l_c) + post_mm
    t_ms = 1000.0 * l_total / v_turn
    return v_turn, v_in, v_out, t_ms, bottleneck


def eval_perturbed_clearance(
    task: CurveTask,
    xs: np.ndarray,
    ys: np.ndarray,
    ths: np.ndarray,
    obs: np.ndarray,
) -> float:
    """
    Evaluate worst-case clearance across all 9 entry perturbations:
      lateral_err in {-5, 0, +5} mm (perpendicular to entry heading)
      heading_err in {-2, 0, +2} deg (rotation around entry point p0)
    """
    th0 = math.radians(task.theta0_deg)
    nx, ny = -math.sin(th0), math.cos(th0)
    p0x, p0y = task.p0
    # Subsample slightly (every 2 steps = 0.5 mm) for fast perturbation sweep, then refine
    dx0 = xs - p0x
    dy0 = ys - p0y

    worst = 1e9
    for lat in PERTURB_LAT_MM:
        for hdg_deg in PERTURB_HDG_DEG:
            dh = math.radians(hdg_deg)
            ch, sh = math.cos(dh), math.sin(dh)
            xp = p0x + lat * nx + dx0 * ch - dy0 * sh
            yp = p0y + lat * ny + dx0 * sh + dy0 * ch
            thp = ths + dh
            d, _, _, _, _ = rect_to_aabb_distance_batch(xp, yp, thp, obs)
            if d < worst:
                worst = d
    return worst


def evaluate_candidate(
    task: CurveTask,
    l_t: float,
    l_c: float,
    obs: np.ndarray,
    pre_for_180: float = 0.0,
    with_perturb: bool = False,
    ds_max: float = RK4_DS_MAX,
) -> CurveResult | None:
    th0 = math.radians(task.theta0_deg)
    th1 = math.radians(task.theta1_deg)
    dtheta = abs(th1 - th0)

    pre_mm, post_mm, l_t_eff, l_c_eff, end_err = solve_pre_post(
        task.p0, th0, task.p1, th1, l_t, l_c, pre_for_180=pre_for_180
    )
    if pre_mm < -1e-4 or post_mm < -1e-4:
        return None
    pre_mm = max(0.0, pre_mm)
    post_mm = max(0.0, post_mm)

    r_min = (l_t_eff + l_c_eff) / dtheta
    if r_min < R_MIN_REQ - 1e-6:
        return None

    xs, ys, ths, segs = build_full_trajectory(
        task.p0, th0, th1, pre_mm, l_t_eff, l_c_eff, post_mm, ds_max=ds_max
    )
    c_nom, min_idx, _, pt_r, pt_o = rect_to_aabb_distance_batch(xs, ys, ths, obs)
    v_turn, v_in, v_out, t_ms, bottleneck = compute_dynamics(r_min, l_t_eff, l_c_eff, pre_mm, post_mm)
    c_pert = eval_perturbed_clearance(task, xs, ys, ths, obs) if with_perturb else c_nom

    ok_nom = c_nom >= CLEAR_NOM_TARGET
    ok_pert = c_pert > 0.0
    if ok_nom and ok_pert:
        status = "PASS"
    elif c_nom > 0.0 and ok_pert:
        status = "TIGHT"
    elif c_nom > 0.0:
        status = "PERT_HIT"
    else:
        status = "COLLIDE"

    return CurveResult(
        task=task,
        r_min=r_min,
        l_t=l_t_eff,
        l_c=l_c_eff,
        l_arc=2.0 * l_t_eff + l_c_eff,
        pre_mm=pre_mm,
        post_mm=post_mm,
        end_err_mm=end_err,
        v_turn=v_turn,
        v_in=v_in,
        v_out=v_out,
        t_ms=t_ms,
        clear_nom=c_nom,
        clear_perturb=c_pert,
        bottleneck=bottleneck,
        status=status,
        xs=xs,
        ys=ys,
        ths=ths,
        segs=segs,
        min_idx=min_idx,
        pt_robot=pt_r,
        pt_obs=pt_o,
    )


def optimize_curve(task: CurveTask) -> CurveResult:
    """
    Grid-search + local refinement over (L_t, L_c) [and pre_mm for SS180].
    Objective:
      1. Strictly enforce pre >= 0, post >= 0, R_min >= 42.0 mm.
      2. Maximize nominal clearance up to strong safety margin (especially for hard curves),
         and once >= CLEAR_NOM_TARGET, favor higher clearance + higher speed (shorter T_ms).
    """
    obs = task_obstacles(task)
    dtheta = math.radians(task.angle_deg)
    best: CurveResult | None = None
    best_score = -1e18

    def score_of(res: CurveResult) -> float:
        # Prioritize achieving >= CLEAR_NOM_TARGET first, then balance clearance and speed
        if res.clear_nom < CLEAR_NOM_TARGET:
            return res.clear_nom * 100.0 + 0.01 * res.v_turn
        # Above target: reward extra clearance up to 22 mm strongly, plus speed
        extra_clear = min(res.clear_nom - CLEAR_NOM_TARGET, 10.0)
        return 1200.0 + extra_clear * 20.0 + 0.12 * res.v_turn

    if abs(task.angle_deg - 180.0) < 1e-6:
        # SS180: sweep ratio alpha = L_c / L_t up to 10.0 (allows short L_t so nose clears East wall!) and pre_mm
        for alpha in np.linspace(0.5, 10.0, 48):
            for pre in np.linspace(0.0, 45.0, 24):
                res = evaluate_candidate(task, 40.0, 40.0 * float(alpha), obs, pre_for_180=float(pre), ds_max=3.0)
                if res is None or res.l_t < 18.0:
                    continue
                sc = score_of(res)
                if sc > best_score:
                    best_score = sc
                    best = res
        assert best is not None
        # Fine local refinement around best (alpha, pre)
        a0 = best.l_c / best.l_t
        p0 = best.pre_mm
        for alpha in np.linspace(max(0.0, a0 - 0.8), a0 + 0.8, 25):
            for pre in np.linspace(max(0.0, p0 - 4.0), p0 + 4.0, 21):
                res = evaluate_candidate(task, 40.0, 40.0 * float(alpha), obs, pre_for_180=float(pre), ds_max=1.0)
                if res is None or res.l_t < 18.0:
                    continue
                sc = score_of(res)
                if sc > best_score:
                    best_score = sc
                    best = res
        assert best is not None
        # Final high-res evaluation (ds <= 0.25 mm) with perturbation sweep
        final = evaluate_candidate(
            task, best.l_t, best.l_c, obs, pre_for_180=best.pre_mm, with_perturb=True, ds_max=RK4_DS_MAX
        )
        assert final is not None
        return final

    # Non-180 deg curves:
    # Phase 1 spec: 45 deg & 90 deg (SS90, SD45, DS45, DD90) use pure sin^2 (L_c = 0);
    #               135 deg (SD135, DS135) use trapezoidal C^2 (Sin^2 - Arc - Sin^2, L_c >= 0).
    pure_sin2 = task.angle_deg <= 90.0
    frac_grid = np.array([0.0]) if pure_sin2 else np.linspace(0.0, 0.80, 25)
    r_max_search = 155.0 if task.angle_deg <= 90.0 else 110.0
    for r_min in np.linspace(R_MIN_REQ, r_max_search, 60 if pure_sin2 else 45):
        total_lc_lt = float(r_min) * dtheta
        for frac_c in frac_grid:
            l_t = (1.0 - float(frac_c)) * total_lc_lt
            l_c = float(frac_c) * total_lc_lt
            if l_t < 18.0:  # avoid overly abrupt jerk ramp
                continue
            res = evaluate_candidate(task, l_t, l_c, obs, ds_max=2.0)
            if res is None:
                continue
            sc = score_of(res)
            if sc > best_score:
                best_score = sc
                best = res

    assert best is not None, f"No feasible solution found for {task.name}"

    # Local refinement around best (r_min, frac_c)
    r0 = best.r_min
    fc0 = 0.0 if pure_sin2 else (best.l_c / (best.l_t + best.l_c))
    frac_fine = np.array([0.0]) if pure_sin2 else np.linspace(max(0.0, fc0 - 0.10), min(0.82, fc0 + 0.10), 21)
    for r_min in np.linspace(max(R_MIN_REQ, r0 - 5.0), r0 + 5.0, 41 if pure_sin2 else 21):
        total_lc_lt = float(r_min) * dtheta
        for frac_c in frac_fine:
            l_t = (1.0 - float(frac_c)) * total_lc_lt
            l_c = float(frac_c) * total_lc_lt
            if l_t < 18.0:
                continue
            res = evaluate_candidate(task, l_t, l_c, obs, ds_max=1.0)
            if res is None:
                continue
            sc = score_of(res)
            if sc > best_score:
                best_score = sc
                best = res

    assert best is not None
    # Round L_t and L_c cleanly to 0.5 mm (keeps C table neat), re-solve exact pre/post at ds <= 0.25 mm
    l_t_clean = round(best.l_t * 2.0) / 2.0
    l_c_clean = round(best.l_c * 2.0) / 2.0
    final = evaluate_candidate(task, l_t_clean, l_c_clean, obs, with_perturb=True, ds_max=RK4_DS_MAX)
    if final is None:
        final = evaluate_candidate(task, best.l_t, best.l_c, obs, with_perturb=True, ds_max=RK4_DS_MAX)
    assert final is not None
    return final


# ==============================================================================
# 6. CHAINED DEMO PATH: ORTHO -> SD45 -> DIAG(2) -> DD90 -> DIAG(1) -> DS135 -> ORTHO
# ==============================================================================
def build_chained_demo(res_map: Dict[str, CurveResult]):
    """
    Chain exact edge-midpoint primitives with zero gap:
      1. ORTHO(1) : (-180, 90) -> (0, 90)         [heading 0 deg]
      2. SD45(+1) : (0, 90)    -> (270, 180)      [0 -> +45 deg]
      3. DIAG(2)  : (270, 180) -> (450, 360)      [heading +45 deg, 2 * 127.279 mm]
      4. DD90(+1) : (450, 360) -> (450, 720)      [+45 -> +135 deg, 2-cell safe DD90]
      5. DIAG(1)  : (450, 720) -> (360, 810)      [heading +135 deg, 1 * 127.279 mm]
      6. DS135(+1): (360, 810) -> (180, 810)      [+135 -> +270 (-90 deg), rotated +90 deg from (0,-90)->(0,90)]
      7. ORTHO(1) : (180, 810) -> (180, 630)?     Wait: (180, 810) is a VERTICAL edge (West edge of (1,4))!
         Wait: check DS135(+1) rotated +90 deg CCW from canonical (0, -90) [+45] -> (0, 90) [+180]:
         d = (0, +180) rotated +90 deg CCW = (-180, 0)!
         So from (360, 810) [West edge of (2,4), +135 deg], DS135(+1) ends at (180, 810) [West edge of (1,4), -90 deg]?
         No, heading -90 deg needs a HORIZONTAL edge midpoint (x = k*180 + 90)!
         Check parity: canonical DD90 starts on a VERTICAL edge (0, -90) and ends on a VERTICAL edge (0, 270)!
         If we rotate DD90 by 0 deg starting from a VERTICAL edge (360, 270) = DIAG(1) after (270, 180), OR
         after DIAG(2) -> (450, 360) [HORIZONTAL edge, y=2*180], wait: (450, 360) -> (450, 720) is also HORIZONTAL!
         Then DIAG(1) from (450, 720) [+135 deg] lands on (360, 810) [VERTICAL edge], and DS135(+1) from a VERTICAL edge
         at +135 deg? Wait: canonical DS135 starts at (0, -90) [VERTICAL edge, +45 deg] and ends at (0, 90) [VERTICAL edge, +180 deg].
         Rotating by +90 deg CCW maps VERTICAL edges -> HORIZONTAL edges!
         So DS135(+1) rotated +90 deg CCW MUST start on a HORIZONTAL edge (x = k*180 + 90, y = m*180) and end on a HORIZONTAL edge!
         Check: from (270, 180) [H-edge] + DIAG(2) -> (450, 360) [H-edge]:
           Wait: after SD45 -> (270, 180) [H-edge], DIAG(2) -> (450, 360) [H-edge].
           If DD90 starts at (450, 360) [H-edge], wait: canonical DD90 (0,-90)->(0,270) starts on V-edge (0,-90) and turns around
           posts at x=0 and x=180. Shifted by (+450, +450) it would put posts at x=450 (HALF-CELL!) — WRONG PARITY!
           A V-edge turn MUST start on a V-edge!
           So: SD45 ends at (270, 180) [H-edge] -> DIAG(1) lands at (360, 270) [V-edge], OR DIAG(3) lands at (540, 450) [V-edge]!
           And if we want EXACTLY DIAG(2) before DD90:
             Start SD45 at (0, 90) [V-edge] -> (270, 180) [H-edge] -> DIAG(2) -> (450, 360) [H-edge].
             For a RIGHT turn DD90(-1) (+45 -> -45 deg): mirror of DD90(+1) rotated -90 deg starts on an H-edge (450, 360)
             and ends on an H-edge (810, 360)!
             Then DIAG(1) (-45 deg) from (810, 360) [H-edge] -> (900, 270) [V-edge]!
             Then DS135(-1) (-45 -> -180 deg, mirror of DS135(+1)) starts on V-edge (900, 270) and ends on V-edge (900, 90) [-180 deg]!
             Then ORTHO(1) (-180 deg) from (900, 90) -> (720, 90) [V-edge]!
         EVERY SINGLE ANCHOR HAS 100% EXACT MAZE GRID PARITY!!
    """
    pieces = []

    def add_straight(p0, th_deg, length_mm, seg_code):
        th = math.radians(th_deg)
        n = max(4, int(math.ceil(length_mm / 0.5)))
        s = np.linspace(0.0, length_mm, n + 1)
        x = p0[0] + s * math.cos(th)
        y = p0[1] + s * math.sin(th)
        t = np.full_like(s, th)
        g = np.full_like(s, seg_code, dtype=np.int32)
        pieces.append((x, y, t, g))
        return (float(x[-1]), float(y[-1]))

    def add_curve(p0, th0_deg, cr: CurveResult, dir_sign: float = 1.0):
        th0 = math.radians(th0_deg)
        th1 = math.radians(th0_deg + dir_sign * cr.task.angle_deg)
        x, y, t, g = build_full_trajectory(p0, th0, th1, cr.pre_mm, cr.l_t, cr.l_c, cr.post_mm, ds_max=0.5)
        pieces.append((x, y, t, g))
        return (float(x[-1]), float(y[-1])), th0_deg + dir_sign * cr.task.angle_deg

    p = (-180.0, 90.0)
    p = add_straight(p, 0.0, CELL_MM, 0)                         # ORTHO(1)   -> (0, 90)   [V-edge, 0 deg]
    p, th = add_curve(p, 0.0, res_map["SD45"], +1.0)             # SD45(+1)   -> (270, 180)[H-edge, +45 deg]
    p = add_straight(p, th, 2.0 * DIAG_STEP_MM, 0)               # DIAG(2)    -> (450, 360)[H-edge, +45 deg]
    p, th = add_curve(p, th, res_map["DD90"], -1.0)              # DD90(-1)   -> (630, 360)[H-edge, -45 deg] (1-cell DD90!)
    p = add_straight(p, th, 1.0 * DIAG_STEP_MM, 0)               # DIAG(1)    -> (720, 270)[V-edge, -45 deg]
    p, th = add_curve(p, th, res_map["DS135"], -1.0)             # DS135(-1)  -> (720, 90) [V-edge, -180 deg]
    p = add_straight(p, th, CELL_MM, 0)                          # ORTHO(1)   -> (540, 90) [V-edge, -180 deg]

    xs = np.concatenate([a[0] for a in pieces])
    ys = np.concatenate([a[1] for a in pieces])
    ths = np.concatenate([a[2] for a in pieces])
    segs = np.concatenate([a[3] for a in pieces])

    # Valid maze walls around this exact chained corridor:
    # (-1,0)->(0,0)->(1,0)->(1,1)->(2,1)->(2,2)->(3,2)->(3,1)->(4,1)->(4,0)->(3,0)
    walls = [
        wall_h(-1, 0), wall_h(-1, 1),
        wall_h(0, 0),  wall_h(0, 1),
        wall_h(1, 0),  wall_v(2, 0),
        wall_v(1, 1),  wall_h(2, 1),
        wall_v(2, 2),  wall_h(2, 3),
        wall_h(3, 3),  wall_v(4, 2),   # 1-cell DD90(-1) corner cell (3,2) N & E walls closed!
        wall_h(4, 2),  wall_v(5, 1),
        wall_v(5, 0),  wall_h(4, 0),
        wall_h(3, 0),  wall_h(3, 1),   # Exit straight corridor (3,0) S & N walls
    ]
    posts = [(c, r) for c in range(-1, 6) for r in range(0, 4)]
    obs = np.array(walls + [post_at(c, r) for (c, r) in posts], dtype=np.float64)
    c_min, min_idx, _, pt_r, pt_o = rect_to_aabb_distance_batch(xs, ys, ths, obs)
    return xs, ys, ths, segs, walls, posts, c_min, min_idx, pt_r, pt_o


# ==============================================================================
# 7. PLOTTING (2x4 GRID) & C HEADER GENERATOR
# ==============================================================================
SEG_COLORS = {
    0: "#1f77b4",  # pre / straight (blue)
    1: "#ff7f0e",  # L_t entry (orange)
    2: "#d62728",  # L_c const arc (red)
    3: "#2ca02c",  # L_t exit (green)
    4: "#9467bd",  # post (purple)
}


def draw_maze_background(ax, walls: List[List[float]], posts: List[Tuple[int, int]], xlim, ylim):
    # 180 mm cell grid
    x0 = int(math.floor(xlim[0] / CELL_MM)) * CELL_MM
    x1 = int(math.ceil(xlim[1] / CELL_MM)) * CELL_MM
    y0 = int(math.floor(ylim[0] / CELL_MM)) * CELL_MM
    y1 = int(math.ceil(ylim[1] / CELL_MM)) * CELL_MM
    for gx in np.arange(x0, x1 + 1, CELL_MM):
        ax.axvline(gx, color="#dddddd", lw=0.7, zorder=0)
    for gy in np.arange(y0, y1 + 1, CELL_MM):
        ax.axhline(gy, color="#dddddd", lw=0.7, zorder=0)

    # Walls (dark gray)
    for w in walls:
        ax.add_patch(Rectangle((w[0], w[1]), w[2] - w[0], w[3] - w[1],
                               facecolor="#555555", edgecolor="#333333", lw=0.6, zorder=2))
    # Corner posts 12x12 mm (near black)
    for (c, r) in posts:
        p = post_at(c, r)
        ax.add_patch(Rectangle((p[0], p[1]), p[2] - p[0], p[3] - p[1],
                               facecolor="#111111", edgecolor="#000000", lw=0.6, zorder=3))


def draw_swept_and_path(ax, xs, ys, ths, segs, min_idx, pt_r, pt_o, c_min):
    # Swept body envelope (semi-transparent polygons sampled every ~4 mm)
    step = max(1, len(xs) // 55)
    polys = [MplPolygon(robot_world_corners(xs[i], ys[i], ths[i]), closed=True)
             for i in range(0, len(xs), step)]
    pc = PatchCollection(polys, facecolor="#4fc3f7", edgecolor="none", alpha=0.14, zorder=4)
    ax.add_collection(pc)

    # Color-coded trajectory segments
    for seg_id, col in SEG_COLORS.items():
        mask = segs == seg_id
        if not np.any(mask):
            continue
        # Plot contiguous runs to avoid connecting disjoint pieces
        idx = np.where(mask)[0]
        splits = np.where(np.diff(idx) > 1)[0] + 1
        for run in np.split(idx, splits):
            if len(run) >= 2:
                ax.plot(xs[run], ys[run], color=col, lw=2.2, zorder=6)

    # Start & end markers
    ax.plot(xs[0], ys[0], "o", color="#1565c0", ms=4.5, zorder=7)
    ax.plot(xs[-1], ys[-1], "s", color="#6a1b9a", ms=4.5, zorder=7)

    # Bold robot body at minimum-clearance pose + nose marker
    rc = robot_world_corners(xs[min_idx], ys[min_idx], ths[min_idx])
    ax.add_patch(MplPolygon(rc, closed=True, facecolor="#ffeb3b", edgecolor="#c62828",
                            alpha=0.45, lw=1.6, zorder=8))
    # Nose direction tick from wheel axle
    ax.plot([xs[min_idx], xs[min_idx] + 45.0 * math.cos(ths[min_idx])],
            [ys[min_idx], ys[min_idx] + 45.0 * math.sin(ths[min_idx])],
            color="#c62828", lw=1.2, zorder=9)

    # Red clearance arrow & label
    ax.annotate(
        "",
        xy=(pt_o[0], pt_o[1]),
        xytext=(pt_r[0], pt_r[1]),
        arrowprops=dict(arrowstyle="<->", color="#d50000", lw=1.5, shrinkA=0, shrinkB=0),
        zorder=10,
    )
    mid = 0.5 * (pt_r + pt_o)
    ax.text(
        mid[0] + 6.0, mid[1] + 6.0, f"{c_min:.1f} mm",
        color="#b71c1c", fontsize=8.5, fontweight="bold",
        bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor="#d50000", alpha=0.9),
        zorder=11,
    )


def save_plot(results: List[CurveResult], out_png: str):
    fig, axes = plt.subplots(2, 4, figsize=(20, 10.5), dpi=160)
    axes_flat = axes.ravel()

    for idx, r in enumerate(results):
        ax = axes_flat[idx]
        t = r.task
        draw_maze_background(ax, t.walls, t.posts, t.view_xlim, t.view_ylim)
        draw_swept_and_path(ax, r.xs, r.ys, r.ths, r.segs, r.min_idx, r.pt_robot, r.pt_obs, r.clear_nom)
        ax.set_xlim(*t.view_xlim)
        ax.set_ylim(*t.view_ylim)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(
            f"{t.name} ({t.angle_deg:.0f} deg) | R={r.r_min:.1f}  v={r.v_turn:.0f} mm/s\n"
            f"Clear: nom={r.clear_nom:.1f} mm, pert={r.clear_perturb:.1f} mm [{r.status}]",
            fontsize=9.5, fontweight="bold",
        )
        ax.tick_params(labelsize=7.5)

    # 8th subplot: chained demo
    ax8 = axes_flat[7]
    res_map = {r.task.name: r for r in results}
    xs, ys, ths, segs, walls, posts, c_min, min_idx, pt_r, pt_o = build_chained_demo(res_map)
    xlim8, ylim8 = (-210.0, 940.0), (-40.0, 580.0)
    draw_maze_background(ax8, walls, posts, xlim8, ylim8)
    draw_swept_and_path(ax8, xs, ys, ths, segs, min_idx, pt_r, pt_o, c_min)
    ax8.set_xlim(*xlim8)
    ax8.set_ylim(*ylim8)
    ax8.set_aspect("equal", adjustable="box")
    ax8.set_title(
        f"CHAINED DEMO: ORTHO->SD45->D(2)->DD90->D(1)->DS135->ORTHO\n"
        f"Min clearance across full chain = {c_min:.1f} mm",
        fontsize=9.2, fontweight="bold",
    )
    ax8.tick_params(labelsize=7.5)

    # Global legend
    from matplotlib.lines import Line2D
    handles = [
        Line2D([0], [0], color=SEG_COLORS[0], lw=2.5, label="pre / straight"),
        Line2D([0], [0], color=SEG_COLORS[1], lw=2.5, label="L_t entry (sin^2)"),
        Line2D([0], [0], color=SEG_COLORS[2], lw=2.5, label="L_c const arc"),
        Line2D([0], [0], color=SEG_COLORS[3], lw=2.5, label="L_t exit (cos^2)"),
        Line2D([0], [0], color=SEG_COLORS[4], lw=2.5, label="post"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=5, fontsize=9.5, frameon=True)
    fig.suptitle(
        f"MODE 2 Diagonal & Smooth Curves (7 CurveSpec_t) — Robot {ROBOT_L_MM:.0f}x{ROBOT_W_MM:.0f} mm "
        f"(rear {X_REAR_MM:.0f}, front +{X_FRONT_MM:.0f}, track {TRACK_WIDTH_MM:.0f} mm) | "
        f"A_lat<={A_LAT_MAX:.0f}, V_whl<={V_WHEEL_MAX:.0f}, A_wdiff<={A_WHEEL_DIFF_MAX:.0f}",
        fontsize=11.5, fontweight="bold", y=0.985,
    )
    fig.tight_layout(rect=[0.0, 0.035, 1.0, 0.955])
    fig.savefig(out_png)
    plt.close(fig)


def write_header_preview(results: List[CurveResult], out_h: str):
    lines = [
        "/*",
        " * curve_specs_preview.h — AUTO-GENERATED PREVIEW by tools/curve_geom_design.py",
        " * Review clearances & parameters before integrating into Core/Inc/pid.h & Core/Src/pid.c.",
        " *",
        f" * Robot body : {ROBOT_L_MM:.1f} x {ROBOT_W_MM:.1f} mm (x_rear={X_REAR_MM:.1f}, x_front=+{X_FRONT_MM:.1f}, track={TRACK_WIDTH_MM:.1f} mm)",
        f" * Maze       : cell={CELL_MM:.1f} mm, wall/post={WALL_MM:.1f} mm, edge-midpoint anchored",
        f" * Limits     : A_LAT_MAX={A_LAT_MAX:.0f} mm/s^2, V_WHEEL_MAX={V_WHEEL_MAX:.0f} mm/s, A_WHEEL_DIFF_MAX={A_WHEEL_DIFF_MAX:.0f} mm/s^2",
        " * Profile    : C^2 Sin^2 (L_t) -> Const Arc (L_c) -> Cos^2 (L_t), dtheta = kappa_max * (L_t + L_c)",
        " * Sign conv  : dir = +1 left (CCW), dir = -1 right (CW, mirror symmetric)",
        " */",
        "#ifndef CURVE_SPECS_PREVIEW_H",
        "#define CURVE_SPECS_PREVIEW_H",
        "",
        "#include <stdint.h>",
        "",
        "typedef enum {",
    ]
    for idx, r in enumerate(results):
        lines.append(f"    {r.task.enum_name:<12} = {idx}U,")
    lines += [
        f"    CURVE_COUNT  = {len(results)}U",
        "} CurveType_t;",
        "",
        "typedef struct {",
        "    float angle_deg;      /* Total turn angle magnitude (deg): 45, 90, 135, 180 */",
        "    float l_t_mm;         /* Entry / exit Sin^2 transition length L_t (mm)      */",
        "    float l_c_mm;         /* Constant-curvature middle arc length L_c (mm)      */",
        "    float kappa_max;      /* Peak curvature 1/R_min (1/mm)                      */",
        "    float pre_mm;         /* Pre-arc straight lead-in from entry midpoint (mm)  */",
        "    float post_mm;        /* Post-arc straight lead-out to exit midpoint (mm)   */",
        "    float v_turn_mms;     /* Max constant center speed in MPROF_RUN (mm/s)      */",
        "} CurveSpec_t;",
        "",
        "static const CurveSpec_t curve_specs[CURVE_COUNT] = {",
    ]
    for r in results:
        k_max = 1.0 / r.r_min
        lines.append(
            f"    /* {r.task.enum_name:<11}: R={r.r_min:5.1f}mm, L_arc={r.l_arc:5.1f}mm, "
            f"clr={r.clear_nom:4.1f}/{r.clear_perturb:4.1f}mm ({r.status}) */"
        )
        lines.append(
            f"    {{ {r.task.angle_deg:5.1f}f, {r.l_t:6.2f}f, {r.l_c:6.2f}f, "
            f"{k_max:.7f}f, {r.pre_mm:6.2f}f, {r.post_mm:6.2f}f, {r.v_turn:6.1f}f }},"
        )
    lines += [
        "};",
        "",
        "#endif /* CURVE_SPECS_PREVIEW_H */",
        "",
    ]
    with open(out_h, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_png = os.path.join(script_dir, "curve_geom_7curves.png")
    out_h = os.path.join(script_dir, "curve_specs_preview.h")

    tasks = make_curve_tasks()
    results: List[CurveResult] = [optimize_curve(t) for t in tasks]

    # Print formatted summary table
    hdr = (
        f"{'Name':<6} | {'Angle':>5} | {'R_min':>5} | {'L_t':>5} | {'L_c':>5} | {'L_arc':>5} | "
        f"{'pre_mm':>6} | {'post_mm':>7} | {'v_turn':>6} | {'v_in':>5} | {'v_out':>6} | {'T_ms':>5} | "
        f"{'Clr_Nom':>7} | {'Clr_Prt':>7} | {'Btlneck':<7} | {'Status'}"
    )
    sep = "-" * len(hdr)
    print(sep)
    print(hdr)
    print(sep)
    for r in results:
        print(
            f"{r.task.name:<6} | {r.task.angle_deg:5.0f} | {r.r_min:5.1f} | {r.l_t:5.1f} | {r.l_c:5.1f} | {r.l_arc:5.1f} | "
            f"{r.pre_mm:6.2f} | {r.post_mm:7.2f} | {r.v_turn:6.1f} | {r.v_in:5.1f} | {r.v_out:6.1f} | {r.t_ms:5.1f} | "
            f"{r.clear_nom:7.2f} | {r.clear_perturb:7.2f} | {r.bottleneck:<7} | {r.status}"
        )
    print(sep)
    max_end_err = max(r.end_err_mm for r in results)
    print(f"Max RK4 endpoint closure error across all 7 curves: {max_end_err:.6f} mm (req < 0.01 mm)")

    save_plot(results, out_png)
    write_header_preview(results, out_h)
    print(f"Saved plot  : {out_png}")
    print(f"Saved header: {out_h}")


if __name__ == "__main__":
    main()
