"""0/2-02 twin - a WORLD with obstacles, and two ways to measure clearance to them.

Rung 4 (obstacle stop) needs somewhere to stop. Obstacles are axis-aligned boxes in the world
frame, written into a generated scene so MuJoCo collides with them for real - contact is then
MEASURED from the physics, not inferred from my geometry.

CLEARANCE: the distance from the dog's CENTRE along a motion direction to the nearest obstacle,
measured with a PARALLEL-RAY CORRIDOR across the body's width (rays at lateral offsets, running
along the direction). The governor subtracts the nose radius to get the footprint-edge distance.
The corridor's half-width is the body rectangle's support function perpendicular to the motion:
HALF_LEN*|sin theta| + HALF_WID*|cos theta|, theta = motion angle relative to the body axis. It
over-approximates the rotated rectangle at the corners by up to ~10 cm; that is conservative and
it is the configuration the physics agreed with (zero contacts across every avoidance scenario).

Alternatives tried and REJECTED by measurement, so they are not repeated:
  * an angular fan: only sees lateral intrusions closer than hw*tan(20deg) = 12 cm - avoidance
    drove through walls (2233 contact steps);
  * a disc of the nose radius: blocked gaps he fits through, 34 cm "penetration" on boxes he
    passed 16 cm clear;
  * ignoring rays whose origin sits inside an obstacle ("alongside"): contacts in every scenario;
  * exact per-lane front-edge ray starts (travel distance): forward-only rays missed the body's
    side when pivoting beside a wall - 419 contacts; adding a yaw guard made it 713.
A ray origin inside a box: TruthClearance reports 0 (blocked); RayClearance does NOT - MuJoCo's
mj_ray started inside a geom returns the distance to its EXIT face (measured 2026-08-22: 0.05 m
inside a 0.10 m wall; a corridor call with the centre 0.20 m off a wall gave 2.500 m where the
truth gave 0.000). That is the one semantic difference between the two sources, and it is the
likely reason the staggered-boxes scenario reads 25.3 Nm on truth (a hard stop at 0) and 22.6 on
rays (a soft slow-down to the exit face). Both keep zero physical contacts.

Two implementations, same interface clearance(pose, dir_world, margin=0):
  * TruthClearance  - knows the boxes (ground truth). Built first, to get the behaviour right.
  * RayClearance    - MuJoCo ray casts, the real dog's shape (an L2 LiDAR gives returns).
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

import mujoco

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE / "models" / "unitree_go2"
# Generated scenes live NEXT TO scene.xml: MuJoCo resolves an included model's meshdir relative
# to the top-level file, so a scene written anywhere else cannot find the meshes (measured:
# "Error opening file .../base_0.obj"). They are gitignored (scene_gen_*.xml).
GEN_DIR = MODEL_DIR

# The body is a RECTANGLE, not a disc. From go2.xml: the nose (face sphere) is 0.340 m ahead of the
# base origin; the widest lateral point is a foot at hip 0.0465 + thigh 0.0955 + foot radius 0.022
# = 0.164 m, plus half of the largest strafing stride (LAT_MAX 0.323 * t_stance 0.3 / 2 = 0.048)
# = 0.212 m.
HALF_LEN = 0.340
HALF_WID = 0.212
RAYS = 5


def corridor_half_width(yaw, dx, dy):
    theta = math.atan2(dy, dx) - yaw
    return HALF_LEN * abs(math.sin(theta)) + HALF_WID * abs(math.cos(theta))


class Box:
    """Axis-aligned box: centre (x, y), half-sizes (hx, hy), height h (sits on the floor)."""

    def __init__(self, x, y, hx, hy, h=0.4, name=None):
        self.x, self.y, self.hx, self.hy, self.h = float(x), float(y), float(hx), float(hy), float(h)
        self.name = name

    def surface_distance(self, px, py):
        """Euclidean distance from a point to the box surface (0 inside)."""
        dx = max(abs(px - self.x) - self.hx, 0.0)
        dy = max(abs(py - self.y) - self.hy, 0.0)
        return math.hypot(dx, dy)

    def ray_hit(self, ox, oy, dx, dy):
        """Distance along a ray (unit direction) to the box, or inf. Slab method. An origin
        inside the box reports 0."""
        tmin, tmax = -math.inf, math.inf
        for o, d, cc, hs in ((ox, dx, self.x, self.hx), (oy, dy, self.y, self.hy)):
            if abs(d) < 1e-12:
                if abs(o - cc) > hs:
                    return math.inf
                continue
            t1, t2 = (cc - hs - o) / d, (cc + hs - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
            if tmin > tmax:
                return math.inf
        if tmax < 0:
            return math.inf
        return max(tmin, 0.0)


class World:
    def __init__(self, boxes=(), name="world"):
        self.boxes = [b if isinstance(b, Box) else Box(*b) for b in boxes]
        self.name = name
        for i, b in enumerate(self.boxes):
            b.name = b.name or f"obs_{i}"

    def scene_path(self):
        """Write (once) a scene that includes the Go2 plus the boxes as static collision geoms."""
        GEN_DIR.mkdir(parents=True, exist_ok=True)
        p = GEN_DIR / f"scene_gen_{self.name}.xml"
        geoms = "\n".join(
            f'    <geom name="{b.name}" type="box" size="{b.hx} {b.hy} {b.h/2}" pos="{b.x} {b.y} {b.h/2}" '
            f'rgba="0.75 0.3 0.2 1" friction="0.8"/>' for b in self.boxes)
        xml = f'''<mujoco model="go2 {self.name}">
  <include file="go2.xml"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="-130" elevation="-20"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
{geoms}
  </worldbody>
</mujoco>
'''
        p.write_text(xml, encoding="utf-8", newline="\n")
        return p

    def nearest_surface(self, px, py):
        return min((b.surface_distance(px, py) for b in self.boxes), default=math.inf)


def _offsets(pose, dx, dy, margin):
    hw = corridor_half_width(pose[2], dx, dy) + margin
    return [-hw + 2 * hw * k / (RAYS - 1) for k in range(RAYS)]


class TruthClearance:
    """Ground truth: the boxes, a parallel-ray corridor from the centre along the direction."""

    def __init__(self, world):
        self.world = world

    def attach(self, model, data):
        pass

    def __call__(self, pose, dir_world, margin=0.0):
        ox, oy, _ = pose
        dx, dy = dir_world
        n = math.hypot(dx, dy)
        if n < 1e-9:
            return math.inf
        dx, dy = dx / n, dy / n
        px, py = -dy, dx
        best = math.inf
        for off in _offsets(pose, dx, dy, margin):
            sx, sy = ox + px * off, oy + py * off
            d = min((b.ray_hit(sx, sy, dx, dy) for b in self.world.boxes), default=math.inf)
            best = min(best, d)
        return best


class RayClearance:
    """Phase 2: MuJoCo ray casts from the LiDAR height - the real dog's shape. Same corridor, so
    it means the same thing. Excludes the dog's own geoms and the floor."""

    LIDAR_Z = 0.10                    # above the base origin (Bill: the unit is an L2, mounted on the head)

    def __init__(self):
        self.model, self.data = None, None
        self._own = None
        self._floor = -1

    def attach(self, model, data):
        self.model, self.data = model, data
        base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
        own = set()
        for g in range(model.ngeom):
            b = model.geom_bodyid[g]
            while b > 0:
                if b == base:
                    own.add(g)
                    break
                b = model.body_parentid[b]
        self._own = own
        self._floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")

    def __call__(self, pose, dir_world, margin=0.0):
        if self.model is None:
            return math.inf
        ox, oy, _ = pose
        dx, dy = dir_world
        n = math.hypot(dx, dy)
        if n < 1e-9:
            return math.inf
        dx, dy = dx / n, dy / n
        px, py = -dy, dx
        best = math.inf
        geomid = np.zeros(1, dtype=np.int32)
        vec = np.array([dx, dy, 0.0])
        for off in _offsets(pose, dx, dy, margin):
            pnt = np.array([ox + px * off, oy + py * off, self.LIDAR_Z])
            d = mujoco.mj_ray(self.model, self.data, pnt, vec, None, 1, -1, geomid)
            g = int(geomid[0])
            if d < 0 or g < 0 or g in self._own or g == self._floor:
                continue
            best = min(best, float(d))
        return best
