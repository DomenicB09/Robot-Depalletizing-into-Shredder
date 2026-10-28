"""Exakte Selbstkollisions- und Bodenpruefung fuer den PiPER auf Basis der Visual-Meshes.

Je Koerper werden alle Visual-Meshes (MuJoCo Menagerie) zu einem Dreiecksnetz
zusammengefasst; FCL berechnet Mindestabstaende zwischen nicht benachbarten Koerpern.
"""
import itertools
import fcl
import mujoco
import numpy as np

BODIES = ['base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'link7', 'link8']
ADJACENT = {('base_link', 'link1'), ('link1', 'link2'), ('link2', 'link3'), ('link3', 'link4'),
            ('link4', 'link5'), ('link5', 'link6'), ('link6', 'link7'), ('link6', 'link8'),
            ('link7', 'link8')}
# Gelenkketten, die konstruktiv sehr eng sitzen (kurzes Handgelenk): werden wie benachbart behandelt
STRUCTURAL = {('base_link', 'link2'), ('link3', 'link5')}  # konstruktiv feste Spalte (ca. 6 / 13,5 mm), poseunabhaengig
GRIPPER_BOX_MARGIN = 0.0


def _quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Checker:
    """Ein zusammengefasstes Dreiecksnetz je Koerper (im Koerper-Frame) -> ein FCL-Abstand je Paar."""

    def __init__(self, m, d):
        self.m, self.d = m, d
        self.bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in BODIES}
        verts, faces = {}, {}
        for g in range(m.ngeom):
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
            if name not in self.bid:
                continue
            R = _quat_to_mat(m.geom_quat[g]); t = np.array(m.geom_pos[g])
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_group[g] == 2:
                mid = m.geom_dataid[g]
                v0, nv = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
                f0, nf = m.mesh_faceadr[mid], m.mesh_facenum[mid]
                v = np.array(m.mesh_vert[v0:v0 + nv], dtype=np.float64) @ R.T + t
                f = np.array(m.mesh_face[f0:f0 + nf], dtype=np.int32)
            elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and name in ('link7', 'link8'):
                sx, sy, sz = m.geom_size[g]
                c = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
                v = c @ R.T + t
                f = np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],
                              [0,2,6],[0,6,4],[1,5,7],[1,7,3]], dtype=np.int32)
            else:
                continue
            off = len(verts.get(name, []))
            verts[name] = v if name not in verts else np.vstack([verts[name], v])
            faces[name] = f + off if name not in faces else np.vstack([faces[name], f + off])
        self.verts = verts
        self.geoms = {}
        for name in verts:
            bvh = fcl.BVHModel()
            bvh.beginModel(len(verts[name]), len(faces[name]))
            bvh.addSubModel(verts[name], faces[name])
            bvh.endModel()
            self.geoms[name] = bvh
        self.parts = self.geoms
        self.pairs = [(a, b) for a, b in itertools.combinations(BODIES, 2)
                      if (a, b) not in ADJACENT and (a, b) not in STRUCTURAL
                      and a in self.geoms and b in self.geoms]

    def _obj(self, name):
        b = self.bid[name]
        R = np.array(self.d.xmat[b]).reshape(3, 3)
        return fcl.CollisionObject(self.geoms[name], fcl.Transform(R, np.array(self.d.xpos[b])))

    def _objs(self, name):
        return [self._obj(name)]

    def min_z(self, name):
        b = self.bid[name]
        R = np.array(self.d.xmat[b]).reshape(3, 3)
        return float((self.verts[name] @ R.T + self.d.xpos[b])[:, 2].min())

    def check(self):
        """Gibt (min. Selbstabstand in m, Paar, min. Bodenabstand in m, Koerper) zurueck."""
        objs = {n: self._obj(n) for n in self.geoms}
        best = (np.inf, None)
        req = fcl.DistanceRequest()
        for a, b in self.pairs:
            dist = fcl.distance(objs[a], objs[b], req, fcl.DistanceResult())
            if dist < best[0]:
                best = (dist, (a, b))
        floor = (np.inf, None)
        for n in BODIES[2:]:
            if n in self.geoms:
                z = self.min_z(n)
                if z < floor[0]:
                    floor = (z, n)
        return best[0], best[1], floor[0], floor[1]
