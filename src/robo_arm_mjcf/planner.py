"""
Collision-aware planning of the pick-and-place episode.

Search is RRT-Connect in the five joint angles inside the joint windows, with the arm's convex hulls checked against the
table, the obstacles and the cube (`scene.build_scene`, planning flavour). The cube is an obstacle until it is grasped and part
of the arm afterwards. Obstacles carry a clearance margin. The table and the cube a smaller one, because the fingers go to
5 mm above the table and between the cube's faces.

A path is a few straight joint-space legs found by RRT-Connect and shortened by random shortcuts. The legs are executed rest to
rest (`trajectory.sync_move`), so the executed path is exactly the checked one. The approach and retreat lines are checked
frame by frame. Planning fails with `PlanningFailure` carrying the reason.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import mujoco
import numpy as np

from . import ik as IK
from . import scene as SC
from . import trajectory as T
from .scenario import FAMILY_ID, Scenario

CLEARANCE_MM = 12.0          # obstacles. 8 mm and more pass all 100 S2 development seeds from the stow start (docs/PLANNING.md Table 3), 12 mm is kept for margin
TABLE_CLEARANCE_MM = 2.0
CUBE_CLEARANCE_MM = 3.0
STEP = math.radians(8.0)     # RRT extension step (max joint change)
EDGE_RES = math.radians(2.0) # collision check spacing along an edge
MAX_ITER = 6000
GOAL_BIAS = 0.15
SHORTCUTS = 150

class PlanningFailure(Exception):
    """No admissible plan: `reason` is a short label for the failure category."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason

class CollisionChecker:
    """Collision queries on the planning scene of a scenario."""

    def __init__(self, sc: Scenario, clearance_mm: float = CLEARANCE_MM, table_clearance_mm: float = TABLE_CLEARANCE_MM,
                 cube_clearance_mm: float = CUBE_CLEARANCE_MM):
        self.model = SC.build_scene(sc, dynamic = False, clearance_mm = clearance_mm, cube_clearance_mm = cube_clearance_mm,
                                    table_clearance_mm = table_clearance_mm)
        self.data = mujoco.MjData(self.model)
        self.g_cube = self.model.geom("cube").id
        self.g_carried = self.model.geom("cube_carried").id
        self.arm = {i for i in range(self.model.ngeom) if self.model.geom_contype[i] == SC.ARM}
        self.calls = 0
        self.set_carrying(False)

    def set_carrying(self, carrying: bool):
        m = self.model
        m.geom_contype[self.g_cube], m.geom_conaffinity[self.g_cube] = (0, 0) if carrying else (SC.ENV, SC.ENV | SC.ARM)
        m.geom_contype[self.g_carried], m.geom_conaffinity[self.g_carried] = (SC.ARM, 0) if carrying else (0, 0)
        self.carrying = carrying

    def collides(self, q5: np.ndarray, finger: float) -> bool:
        m, d = self.model, self.data
        d.qpos[:5] = q5
        d.qpos[5] = d.qpos[6] = finger
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        self.calls += 1
        for i in range(d.ncon):
            c = d.contact[i]
            if (c.geom1 in self.arm) != (c.geom2 in self.arm):
                return True
        return False

    def collides_any(self, q5: np.ndarray, fingers: Sequence[float]) -> bool:
        return any(self.collides(q5, f) for f in fingers)

    def edge_free(self, a: np.ndarray, b: np.ndarray, fingers: Sequence[float]) -> bool:
        n = max(1, int(math.ceil(float(np.abs(b - a).max()) / EDGE_RES)))
        for k in range(1, n + 1):
            if self.collides_any(a + (b - a) * (k / n), fingers):
                return False
        return True

def rrt_connect(chk: CollisionChecker, q0: np.ndarray, q1: np.ndarray, lo: np.ndarray, hi: np.ndarray,
                rng: np.random.Generator, fingers: Sequence[float], max_iter: int = MAX_ITER) -> Optional[List[np.ndarray]]:
    """Waypoints from q0 to q1 (both included) or None."""
    if chk.collides_any(q0, fingers) or chk.collides_any(q1, fingers):
        return None
    if chk.edge_free(q0, q1, fingers):
        return [q0, q1]
    trees = [([q0], [-1]), ([q1], [-1])]          # (nodes, parent index)

    def extend(tree, target):
        nodes, parent = tree
        arr = np.asarray(nodes)
        i = int(np.argmin(np.abs(arr - target).max(axis = 1)))
        d = target - nodes[i]
        dist = float(np.abs(d).max())
        new = target if dist <= STEP else nodes[i] + d * (STEP / dist)
        if not chk.edge_free(nodes[i], new, fingers):
            return None
        nodes.append(new)
        parent.append(i)
        return len(nodes) - 1

    def trace(tree, i):
        nodes, parent = tree
        out = []
        while i != -1:
            out.append(nodes[i])
            i = parent[i]
        return out[::-1]

    for it in range(max_iter):
        a, b = (0, 1) if it % 2 == 0 else (1, 0)
        target = (trees[b][0][0] if rng.random() < GOAL_BIAS else rng.uniform(lo, hi))
        ia = extend(trees[a], target)
        if ia is None:
            continue
        qa = trees[a][0][ia]
        while True:                                # greedy connect of the other tree towards the new node
            ib = extend(trees[b], qa)
            if ib is None:
                break
            if np.allclose(trees[b][0][ib], qa):
                pa, pb = trace(trees[a], ia), trace(trees[b], ib)
                path = pa + pb[::-1][1:] if a == 0 else pb + pa[::-1][1:]
                return path
    return None

def shorten(chk: CollisionChecker, path: List[np.ndarray], fingers: Sequence[float], rng: np.random.Generator,
            iters: int = SHORTCUTS) -> List[np.ndarray]:
    path = [np.asarray(p) for p in path]
    for _ in range(iters):
        if len(path) <= 2:
            break
        i, j = sorted(rng.choice(len(path), 2, replace = False))
        if j - i < 2:
            continue
        if chk.edge_free(path[i], path[j], fingers):
            path = path[:i + 1] + path[j:]
    return path

def waypoint_moves(path: Sequence[np.ndarray], g_from: float, g_to: float, lim: T.Limits) -> np.ndarray:
    """Rest-to-rest synchronised moves through the waypoints. The gripper goes from `g_from` to `g_to` on the first leg."""
    rows = None
    g = g_from
    for k in range(len(path) - 1):
        a = np.append(path[k], g)
        g = g_to
        b = np.append(path[k + 1], g)
        seg = T.sync_move(a, b, lim)
        rows = seg if rows is None else np.vstack([rows, seg[1:]])
    return rows

def _check_rows(chk: CollisionChecker, rows: np.ndarray, label: str):
    for r in rows:
        if chk.collides(r[:5], float(r[5]) * (1.0)):
            raise PlanningFailure(f"{label} blocked")

def plan_episode(kin: IK.ArmKinematics, lim: T.Limits, sc: Scenario, q_ready: np.ndarray, finger_open: float,
                 cube_gap_finger: float = 0.005, clearance_mm: float = CLEARANCE_MM, collision_free: bool = True) -> T.Plan:
    """
    The full pick-and-place plan for a scenario. `q_ready` is the 6-vector of the start pose (gripper closed).

    With collision_free = False the plan is returned: straight joint-space transfers, no collision checking (configuration A3).
    """
    pick_hi = np.array([sc.pick_xy[0], sc.pick_xy[1], T.APPROACH_Z])
    pick_lo = np.array([sc.pick_xy[0], sc.pick_xy[1], T.GRASP_Z])
    place_hi = np.array([sc.place_xy[0], sc.place_xy[1], T.APPROACH_Z])
    place_lo = np.array([sc.place_xy[0], sc.place_xy[1], T.GRASP_Z])
    for label, p in (("pick approach", pick_hi), ("pick grasp", pick_lo), ("place approach", place_hi), ("place grasp", place_lo)):
        sol = kin.solve(p, sc.yaw)
        if not sol.ok:
            raise PlanningFailure(f"{label} unreachable: {sol.reason}")
    if not collision_free:
        try:
            return T.plan_pick_place(kin, lim, q_ready, finger_open, sc.pick_xy, sc.yaw, sc.place_xy, sc.yaw)
        except ValueError as e:
            raise PlanningFailure(str(e))
    rng = np.random.default_rng(np.random.SeedSequence([sc.seed, FAMILY_ID[sc.family], 99]))
    chk = CollisionChecker(sc, clearance_mm = clearance_mm)
    lo, hi = kin.lo, kin.hi
    q_pick_hi = kin.solve(pick_hi, sc.yaw).q
    q_place_hi = kin.solve(place_hi, sc.yaw).q
    open_set = (0.0, 0.5 * finger_open, finger_open)
    carry_set = (cube_gap_finger,)
    plan = T.Plan(q = np.zeros((0, 6)))

    def leg(q_a, q_b, fingers, label):
        path = rrt_connect(chk, q_a, q_b, lo, hi, rng, fingers)
        if path is None:
            raise PlanningFailure(f"{label}: no path")
        return shorten(chk, path, fingers, rng)

    chk.set_carrying(False)
    plan.append("start", T.hold(q_ready, 0.2))
    path = leg(q_ready[:5], q_pick_hi, open_set, "to_pick")
    plan.append("to_pick", waypoint_moves(path, 0.0, finger_open, lim))
    plan.append("settle_pick_hi", T.hold(plan.q[-1], 0.2))
    rows = T.line_move(kin, pick_hi, pick_lo, sc.yaw, finger_open, lim)
    _check_rows(chk, rows, "pick descent")
    plan.append("descend_pick", rows)
    q = plan.q[-1].copy()
    plan.append("settle_pick_lo", T.hold(q, 0.3))
    q[5] = 0.0
    plan.append("close", np.vstack([T.sync_move(plan.q[-1], q, lim), T.hold(q, T.GRIPPER_DWELL)]))
    chk.set_carrying(True)
    rows = T.line_move(kin, pick_lo, pick_hi, sc.yaw, 0.0, lim)
    _check_rows_carry(chk, rows, cube_gap_finger, "pick rise")
    plan.append("rise_pick", rows)
    path = leg(q_pick_hi, q_place_hi, carry_set, "transfer")
    plan.append("transfer", waypoint_moves(path, 0.0, 0.0, lim))
    plan.append("settle_place_hi", T.hold(plan.q[-1], 0.2))
    rows = T.line_move(kin, place_hi, place_lo, sc.yaw, 0.0, lim)
    _check_rows_carry(chk, rows, cube_gap_finger, "place descent")
    plan.append("descend_place", rows)
    q = plan.q[-1].copy()
    plan.append("settle_place_lo", T.hold(q, 0.3))
    q[5] = finger_open
    plan.append("release", np.vstack([T.sync_move(plan.q[-1], q, lim), T.hold(q, T.GRIPPER_DWELL)]))
    chk.set_carrying(False)
    chk.model.geom_contype[chk.g_cube] = 0                    # the cube now sits at the target, it is no longer in the pick area
    chk.model.geom_conaffinity[chk.g_cube] = 0
    rows = T.line_move(kin, place_lo, place_hi, sc.yaw, finger_open, lim)
    _check_rows(chk, rows, "place rise")
    plan.append("rise_place", rows)
    path = leg(q_place_hi, q_ready[:5], open_set, "return")
    plan.append("return", waypoint_moves(path, finger_open, 0.0, lim))
    plan.append("end", T.hold(q_ready, 0.4))
    return plan

def _check_rows_carry(chk: CollisionChecker, rows: np.ndarray, finger: float, label: str):
    for r in rows:
        if chk.collides(r[:5], finger):
            raise PlanningFailure(f"{label} blocked")