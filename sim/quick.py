"""The source planner's check of arm and hand against the items, with the distance bounds computed for all pairs at once.

Same names in the same order as XArm7TableEnv._object_hits: bounding tests in one array step, then the same exact distance query for
the pairs that remain. checks/test_quick.py compares the two on random poses. The source itself is not changed.
"""
import mujoco
import numpy as np


def install(shelf):
    """Use the fast check in this shelf's planner. Returns the original."""
    e, m, d = shelf.e, shelf.e.model, shelf.e.ik_data
    old, rg = shelf._base_hits, np.asarray(e._robot_geoms, int)
    N, cols = len(e.objects), np.asarray(e._col_ids, int)
    own = [(j, int(h)) for j, hs in enumerate(e._obj_geoms) for h in hs]
    who, geoms = np.array([j for j, _ in own]), np.array([h for _, h in own])
    bodies = np.array([m.body(o["name"]).id for o in e.objects])               # the source reads body positions, not joint values
    rr, col_r, geo_r, names, fingers = m.geom_rbound[rg], np.asarray(e._col_r, float), m.geom_rbound[geoms], [o["name"] for o in e.objects], {}

    def hits(q, margin=None, every=False):
        margin = shelf.TS.OBJECT_MARGIN if margin is None else margin
        if not e.object_check:
            return []
        d.qpos[:] = e.data.qpos
        d.qpos[e.qadr] = q
        w = e._check_width
        if w is not None:
            if w not in fingers:
                fingers[w] = e._finger_q(w)
            d.qpos[e.grip_qadr] = fingers[w]
        if len(cols):
            m.geom_pos[cols, :2] = e.data.xpos[bodies, :2]
        mujoco.mj_kinematics(m, d)
        x, out = d.geom_xpos[rg], []
        skip = np.zeros(N, bool)
        if not every and e._focus_i is not None:
            skip[e._focus_i] = True
        for n in e._excuse:                                                   # names such as item~front come from the held item, not from here
            if n in e.obj_index:
                skip[e.obj_index[n]] = True
        if len(cols):
            v = x[:, None, :2] - d.geom_xpos[cols, :2]
            near = (v * v).sum(-1) < (rr[:, None] + col_r + margin) ** 2
            for j in np.flatnonzero(near.any(0) & ~skip):
                if any(mujoco.mj_geomDistance(m, d, int(g), int(cols[j]), margin, None) < margin for g in rg[near[:, j]]):
                    out.append(names[j])
        skip = np.zeros(N, bool)
        if not every and e._focus_i is not None:
            skip[e._focus_i] = True
        v = x[:, None] - d.geom_xpos[geoms]
        near, last = (v * v).sum(-1) < (rr[:, None] + geo_r + margin) ** 2, None
        for k in np.flatnonzero(near.any(0) & ~skip[who]):
            j = who[k]
            if j != last and any(mujoco.mj_geomDistance(m, d, int(g), int(geoms[k]), margin, None) < margin for g in rg[near[:, k]]):
                out.append(names[j])
                last = j
        return out
    shelf._base_hits = hits
    return old
