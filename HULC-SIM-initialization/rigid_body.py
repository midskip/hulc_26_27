import argparse
import sys
from pathlib import Path

import numpy as np


def read_stl(path):
    data = Path(path).read_bytes()

    if len(data) >= 84:
        n_tri = int(np.frombuffer(data[80:84], dtype="<u4")[0])
        if len(data) == 84 + 50 * n_tri:
            dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            recs = np.frombuffer(data, dtype=dtype, count=n_tri, offset=84)
            return recs["v"].astype(np.float64)

    verts = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            verts.append([float(parts[1]), float(parts[2]), float(parts[3])])

    if not verts or len(verts) % 3 != 0:
        raise ValueError(f"{path} is not a readable STL file")

    return np.array(verts, dtype=np.float64).reshape(-1, 3, 3)


def write_binary_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    lens = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.where(lens > 0, normals / np.where(lens > 0, lens, 1), 0).astype(np.float32)

    dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    recs = np.zeros(len(tris), dtype=dtype)
    recs["n"] = normals
    recs["v"] = tris

    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(np.array([len(tris)], dtype="<u4").tobytes())
        f.write(recs.tobytes())


def box_triangles(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    p = np.array(
        [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ]
    )
    quads = [
        (0, 3, 2, 1),
        (4, 5, 6, 7),
        (0, 1, 5, 4),
        (1, 2, 6, 5),
        (2, 3, 7, 6),
        (3, 0, 4, 7),
    ]
    tris = []
    for a, b, c, d in quads:
        tris.append([p[a], p[b], p[c]])
        tris.append([p[a], p[c], p[d]])
    return np.array(tris)


def voxelize(tris, h):
    mins = tris.reshape(-1, 3).min(axis=0)
    maxs = tris.reshape(-1, 3).max(axis=0)
    n = np.maximum(np.ceil((maxs - mins) / h - 1e-9).astype(int), 1)

    xc = mins[0] + (np.arange(n[0]) + 0.5) * h
    yc = mins[1] + (np.arange(n[1]) + 0.5) * h
    zc = mins[2] + (np.arange(n[2]) + 0.5) * h

    jx = 3.1e-6 * h
    jy = 1.7e-6 * h

    ax, ay, az = tris[:, 0, 0], tris[:, 0, 1], tris[:, 0, 2]
    bx, by, bz = tris[:, 1, 0], tris[:, 1, 1], tris[:, 1, 2]
    cx, cy, cz = tris[:, 2, 0], tris[:, 2, 1], tris[:, 2, 2]

    nz = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
    den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
    valid = np.abs(den) > 1e-18

    txmin = tris[:, :, 0].min(axis=1)
    txmax = tris[:, :, 0].max(axis=1)
    tymin = tris[:, :, 1].min(axis=1)
    tymax = tris[:, :, 1].max(axis=1)

    winding_cols = []
    parity_cols = []
    unbalanced = 0

    for ix, x0 in enumerate(xc):
        x = x0 + jx
        in_x = valid & (txmin <= x) & (x <= txmax)
        if not in_x.any():
            continue
        for iy, y0 in enumerate(yc):
            y = y0 + jy
            sel = np.nonzero(in_x & (tymin <= y) & (y <= tymax))[0]
            if sel.size == 0:
                continue

            d = den[sel]
            l1 = ((by[sel] - cy[sel]) * (x - cx[sel]) + (cx[sel] - bx[sel]) * (y - cy[sel])) / d
            l2 = ((cy[sel] - ay[sel]) * (x - cx[sel]) + (ax[sel] - cx[sel]) * (y - cy[sel])) / d
            l3 = 1.0 - l1 - l2
            hit = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
            if not hit.any():
                continue

            s = sel[hit]
            z = l1[hit] * az[s] + l2[hit] * bz[s] + l3[hit] * cz[s]
            sign = np.where(nz[s] < 0, 1, -1)

            order = np.argsort(z, kind="stable")
            z = z[order]
            sign = sign[order]

            cum = np.concatenate(([0], np.cumsum(sign)))
            if cum[-1] != 0:
                unbalanced += 1

            below = np.searchsorted(z, zc)
            winding_cols.append((ix, iy, cum[below] != 0))
            parity_cols.append((ix, iy, (below % 2) == 1))

    use = winding_cols
    if unbalanced:
        print(
            f"WARNING: {unbalanced} voxel columns had unbalanced surface crossings "
            "(open mesh or inconsistent triangle orientation); using even-odd fill instead.",
            file=sys.stderr,
        )
        use = parity_cols

    pts = []
    for ix, iy, inside in use:
        k = np.nonzero(inside)[0]
        if k.size:
            pts.append(np.column_stack([np.full(k.size, xc[ix]), np.full(k.size, yc[iy]), zc[k]]))

    if not pts:
        return np.zeros((0, 3))
    return np.vstack(pts)


def mass_properties(centers, h, density):
    n = len(centers)
    mv = density * h**3
    mass = n * mv
    cm = centers.mean(axis=0)
    rel = centers - cm

    r2 = np.sum(rel**2, axis=1)
    inertia = mv * (np.sum(r2) * np.eye(3) - rel.T @ rel)
    inertia += n * mv * h**2 / 6.0 * np.eye(3)

    return mv, mass, cm, rel, inertia


def build_body(stl_path, scale, density, voxel_m):
    tris = read_stl(stl_path) * scale
    centers = voxelize(tris, voxel_m)

    if len(centers) == 0:
        raise ValueError(
            f"No voxels were filled for {stl_path} at voxel_m={voxel_m}. "
            "Use a smaller voxel_m, check stl_scale, or check that the mesh is closed."
        )
    if len(centers) > 500_000:
        print(
            f"WARNING: {len(centers)} voxels; the simulation will be slow. Increase voxel_m.",
            file=sys.stderr,
        )

    mv, mass, cm, rel, inertia = mass_properties(centers, voxel_m, density)
    extent = float((tris.reshape(-1, 3).max(axis=0) - tris.reshape(-1, 3).min(axis=0)).max())

    return {
        "voxel_pos_m": rel,
        "voxel_mass_kg": mv,
        "mass_kg": mass,
        "inertia_kg_m2": inertia,
        "cm_stl_m": cm,
        "extent_m": extent,
        "voxel_m": float(voxel_m),
        "n_voxels": int(len(centers)),
    }


def save_body(path, body):
    from scipy.io import savemat

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    savemat(str(path), {k: np.asarray(v, dtype=np.float64) for k, v in body.items()})


def main():
    parser = argparse.ArgumentParser(description="Voxelize an STL and print its mass properties")
    parser.add_argument("stl", type=Path)
    parser.add_argument("--density", type=float, required=True, help="kg/m^3")
    parser.add_argument("--voxel", type=float, default=0.1, help="voxel size in meters")
    parser.add_argument("--scale", type=float, default=1.0, help="STL units to meters")
    args = parser.parse_args()

    body = build_body(args.stl, args.scale, args.density, args.voxel)
    np.set_printoptions(precision=6, suppress=False)
    print(f"voxels:  {body['n_voxels']}")
    print(f"mass:    {body['mass_kg']:.6g} kg")
    print(f"CM (STL frame, m): {body['cm_stl_m']}")
    print("inertia about CM (kg m^2):")
    print(body["inertia_kg_m2"])


if __name__ == "__main__":
    main()
