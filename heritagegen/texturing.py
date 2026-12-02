"""heritagegen.texturing: turn every visible primitive into a textured mesh with world-space (tri-planar) UVs.

Each visible primitive of the scene is converted to a triangle mesh and merged with the ornament of the same
material. For every triangle the dominant axis of its normal selects the projection plane (xy, yz or xz), and
the UV coordinates are the world coordinates divided by the texture's tile size in metres. Patterns therefore
keep their real scale and line up across neighbouring parts. A site can split a material into several textures
by face (for example floors and ceilings of the same slab) with a rule function.
"""
import os
import numpy as np
import trimesh

from .core import B, DECOR, add


def put_obj(base, text, suffix=""):
    """Write <base>.obj. A variant build (suffix, e.g. "_ramp") reuses the base file when the content is
    identical and writes <base><suffix>.obj otherwise, so variants share every mesh that does not differ."""
    fn = base + ".obj"
    if suffix:
        if os.path.exists(fn) and open(fn).read() == text:
            return fn
        fn = base + suffix + ".obj"
    open(fn, "w").write(text)
    return fn


def corner_normals(V, F, crease_deg=30.0):
    """Per-corner normals: each corner averages the normals of the faces around its vertex that lie within
    crease_deg of its own face, so boxes stay sharp and domes and columns look round. Gazebo's OBJ loader does
    not compute normals, so meshes without them render dark there."""
    tri = V[F]
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area2 = np.linalg.norm(fn, axis=1)
    fn = fn / (area2[:, None] + 1e-12)
    cosc = np.cos(np.radians(crease_deg))
    cv = F.ravel(); cf = np.arange(cv.size) // 3                 # corner -> vertex, corner -> face
    order = np.argsort(cv, kind="stable"); sv = cv[order]
    starts = np.flatnonzero(np.r_[True, sv[1:] != sv[:-1]]); counts = np.diff(np.r_[starts, sv.size])
    grp = np.repeat(np.arange(starts.size), counts)               # group of each sorted corner
    rep = counts[grp]                                              # pairs per sorted corner
    a_ = np.repeat(np.arange(sv.size), rep)
    off = np.arange(rep.sum()) - np.repeat(np.cumsum(rep) - rep, rep)
    b_ = np.repeat(starts[grp], rep) + off                         # every corner sharing the vertex
    fa, fb = cf[order[a_]], cf[order[b_]]
    w = area2[fb] * (np.einsum("ij,ij->i", fn[fa], fn[fb]) > cosc)
    acc = np.zeros((sv.size, 3)); np.add.at(acc, a_, fn[fb] * w[:, None])
    l = np.linalg.norm(acc, axis=1)
    acc = np.where(l[:, None] > 1e-12, acc / np.maximum(l, 1e-12)[:, None], fn[cf[order]])
    out = np.empty((cv.size, 3)); out[order] = acc
    return out.reshape(-1, 3, 3)


def obj_text(V, F, header, uv=None):
    """OBJ text with per-corner normals and, if given, per-corner UVs (array (nF, 3, 2))."""
    nrm = np.round(corner_normals(V, F), 3).reshape(-1, 3) + 0.0      # + 0.0 turns -0.0 into 0.0
    nq, ninv = np.unique(nrm, axis=0, return_inverse=True); ninv = ninv.reshape(-1, 3)
    txt = header + "".join("v %.4f %.4f %.4f\n" % tuple(v) for v in V) + "".join("vn %.3f %.3f %.3f\n" % tuple(n) for n in nq)
    if uv is None:
        return txt + "".join("f %d//%d %d//%d %d//%d\n" % (a + 1, na + 1, b_ + 1, nb + 1, c + 1, nc + 1)
                             for (a, b_, c), (na, nb, nc) in zip(F, ninv))
    uq, inv = np.unique(np.round(uv, 4).reshape(-1, 2), axis=0, return_inverse=True); inv = inv.reshape(-1, 3)
    return (txt + "".join("vt %.4f %.4f\n" % tuple(t) for t in uq)
            + "".join("f %d/%d/%d %d/%d/%d %d/%d/%d\n" % (a + 1, ta + 1, na + 1, b_ + 1, tb + 1, nb + 1, c + 1, tc + 1, nc + 1)
                      for (a, b_, c), (ta, tb, tc), (na, nb, nc) in zip(F, inv, ninv)))


def obj_with_uv(V, F, tile, header):
    """OBJ text with per-corner tri-planar UVs (u, v in metres / tile) and normals."""
    tri = V[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm /= (np.linalg.norm(nrm, axis=1)[:, None] + 1e-12)
    ax = np.argmax(np.abs(nrm), axis=1)
    uv = np.empty((len(F), 3, 2))
    uv[ax == 2] = tri[ax == 2][:, :, [0, 1]]; uv[ax == 0] = tri[ax == 0][:, :, [1, 2]]; uv[ax == 1] = tri[ax == 1][:, :, [0, 2]]
    return obj_text(V, F, header % tile, uv / tile)


def prim_mesh(b):
    """Triangle mesh of one primitive element in world coordinates (None for meshes)."""
    x, y, z = b["c"]
    if b["shape"] == "box": m = trimesh.creation.box(extents=b["s"][:3])
    elif b["shape"] in ("cyl", "cyl8"): m = trimesh.creation.cylinder(radius=b["s"][0], height=b["s"][1], sections=8 if b["shape"] == "cyl8" else 20)
    elif b["shape"] == "sph": m = trimesh.creation.icosphere(subdivisions=2, radius=b["s"][0])
    else: return None
    R = trimesh.transformations.euler_matrix(b["roll"], b.get("pitch", 0.0), b["yaw"], "sxyz"); m.apply_transform(R)
    m.apply_translation((x, y, z)); return m


def absorb_primitives(mesh_materials=("dome",)):
    """Move every visible primitive into DECOR (marked novis, so exporters keep only its collision).
    Mesh elements whose material is listed in mesh_materials are absorbed too, so they get UVs."""
    for b in B:
        if b["kind"] == "coll" or b["shape"] == "mesh" and b["col"] not in mesh_materials: continue
        if b["shape"] == "mesh":
            m = trimesh.load(b["s"][0], force="mesh"); m.apply_translation(b["c"]); DECOR[b["col"]].append(m); b["novis"] = True; continue
        m = prim_mesh(b)
        if m is not None: DECOR[b["col"]].append(m); b["novis"] = True


def export_decor(tag, suffix, texinfo, mat_tex, face_rules=None, header="# tri-planar UVs, tile %.2f m\n", verbose=True):
    """Write one OBJ per material (or per material and texture) and add mesh elements that reference them.

    texinfo    {texture: {"file", "tile_m", "roughness"}} (empty = flat colours)
    mat_tex    {material: texture}
    face_rules f(mat, tex, tri, nrm, cz) -> {texture: boolean mask over triangles} or None (one texture)"""
    for mat, ms in DECOR.items():
        mesh = trimesh.util.concatenate(ms)
        tex = mat_tex.get(mat) if texinfo else None
        if not tex:
            fn = put_obj(f"decor_{mat}_{tag}", obj_text(np.asarray(mesh.vertices), np.asarray(mesh.faces), "# flat colour\n"), suffix)
            add("DECOR", "vis", "mesh", (0.0, 0.0, 0.0), (fn,), mat, mesh=f"decor_{mat}"); continue
        V, F = np.asarray(mesh.vertices), np.asarray(mesh.faces)
        tri = V[F]; nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nrm /= (np.linalg.norm(nrm, axis=1)[:, None] + 1e-12)
        cz = tri[:, :, 2].mean(1)
        parts = (face_rules(mat, tex, tri, nrm, cz) if face_rules else None) or {tex: np.ones(len(F), bool)}
        for tname, sel in parts.items():
            if not sel.any(): continue
            sub = trimesh.Trimesh(V, F[sel], process=False); sub.remove_unreferenced_vertices()
            fn = put_obj(f"decor_{mat}_{tname}_{tag}", obj_with_uv(np.asarray(sub.vertices), np.asarray(sub.faces), texinfo[tname]["tile_m"], header), suffix)
            add("DECOR", "vis", "mesh", (0.0, 0.0, 0.0), (fn,), mat, mesh=f"decor_{mat}_{tname}", tex=tname)
        if verbose: print(f"  {mat}: {len(F)} triangles -> {', '.join(k for k, v in parts.items() if v.any())}")
