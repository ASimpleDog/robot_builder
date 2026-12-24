"""Make the appearance meshes of the library motors from the makers' STEP files.

    git clone https://github.com/RobStride/Product_Information
    uv run --isolated --with cadquery-ocp python tools/import_motor_skins.py robstride Product_Information

The first argument names a maker in SOURCES, the second the folder that holds its files. For each motor of that
maker the tool reads the STEP file, drops the faces that cannot be seen from outside, picks the tessellation that
stays under ``--faces`` triangles, moves the mesh into the motor frame of this package (origin at the centre of
the mounting face, +z towards the output, +x towards the cable outlet) and writes
``src/robot_bones/library/motor_skins/<motor>.rgsk``. ``--measure`` also prints the sizes of the three cylinders
that the mesh suggests, next to the ones of the motor file.

The STEP files have their own frames. SOURCES holds, for each file, what was read off its flat faces: which way
the output points along the axis, where the mounting face is on that axis, and at which angle the cable outlet
sits. The axis itself is found from the cylinders of the file.
"""

from __future__ import annotations

import argparse
import gzip
import math
import shutil
import sys
import tempfile
import zipfile
from pathlib import Path

import numpy as np

# For each maker: where its files are published, the folder below the one given on the command line that the file
# names start from, and the motors.
# motor: (file, direction of the output along the file's axis, place of the mounting face on that axis in mm,
#         angle of a cable socket about that axis in degrees).
# Where a motor has two sockets on opposite sides, the angle names one of them.
SOURCES = {
    # RS02 IP67 has a cable in place of the sockets.
    "robstride": {
        "url": "https://github.com/RobStride/Product_Information",
        "root": "Product Literature/CAN2.0",
        "motors": {
            "rs00": ("RS00/RS00-20261117.stp", -1, -5.0, 0.0),
            "rs01": ("RS01/RS01-20261030.stp", -1, -45.5, 14.0),
            "rs02": ("RS02/RS02-20261030.stp", -1, -23.5, 15.0),
            "rs02_ip67": ("RS02/RS02-ip67-20261013.stp", -1, -23.5, -90.0),
            "rs03": ("RS03/RS03-20261030.stp", -1, 2.5, 0.0),
            "rs04": ("RS04/RS04-20261030.stp", 1, 25.0, 255.0),
            "rs05": ("RS05/RS05-20261109.stp", 1, 30.5, 180.0),
            "edulite05": ("EL05/el05.stp", -1, 39.75, 180.0),
            "rs06": ("RS06/RS06-20261223.stp", -1, 0.0, 90.0),
            "rs10p": ("10P/RS10P-20261030.stp", -1, -13.0, 0.0),
        },
    },
    # One repository for each motor; the folder holds the clones side by side. The two ratios of a harmonic
    # motor share one file.
    "damiao": {
        "url": "https://github.com/dmBots",
        "root": "",
        "motors": {
            "dm_j3507": ("DM-J3507-2EC/models/3d/DM-J3507-2EC-3D-20261212.stp", -1, 1.0, 0.0),
            "dm_j4310": ("DM-J4310-2EC/models/3d/DM-J4310-2EC-2D-20261130(新版).stp", -1, 0.5, -30.0),
            "dm_j4310p": ("DM-J4310P-2EC/models/3d/DM-J4310P-2EC-3D-20261130(新款).stp", -1, 1.5, 0.0),
            "dm_j4310m": ("DM-J4310M-2EC/models/3d/DM-J4310M-2EC-3D-20261130.stp", -1, 0.5, 0.0),
            "dm_j4340": ("DM-J4340-2EC/models/3d/DM-J4340-2EC-3D-20261201(新款).stp", -1, 1.0, 0.0),
            "dm_j4340p": ("DM-J4340P-2EC/models/3d/DM-J4340P-2EC-3D-20261201(新款).stp", -1, 1.75, 0.0),
            "dm_j6006": ("DM-J6006-2EC/models/3d/DM-J6006-2EC-3D-20261212.stp", -1, 0.0, 0.0),
            "dm_j6216l": ("DM-J6216L-2EC/models/3d/DM-J6216L-2EC 3D Model.STEP", 1, 61.45, 90.0),
            "dm_j6216p": ("DM-J6216P-2EC/models/3d/DM-J6216P-2EC 3D Model.STEP", 1, 61.45, 90.0),
            "dm_j6248p": ("DM-J6248P-2EC/models/3d/DM-J6248P-2EC-3D-20261201.stp", -1, 2.13, 0.0),
            "dm_j8006": ("DM-J8006-2EC/models/3d/DM-J8006-2EC-3D-20261212.stp", -1, -1.0, 0.0),
            "dm_j8009": ("DM-J8009-2EC/models/3d/DM-J8009-2EC-3D-20261212.stp", -1, 9.7, 180.0),
            "dm_j8009p": ("DM-J8009P-2EC/models/3d/DM-J8009P-2EC-3D-20261212.stp", -1, 9.7, 0.0),
            "dm_j10010": ("DM-J10010-2EC/models/3d/DM-J10010-2EC-3D-20261212.stp.gz", -1, 3.0, 0.0),
            "dm_j10010l": ("DM-J10010L-2EC/models/3d/DM-J10010L-2EC-3D-20261212.stp", -1, -65.44, 0.0),
            "dm_j10422p": ("DM-J10422P-2EC/models/3d/DM-J10422P-2EC-3D-20261212.stp", -1, 14.51, -20.0),
            "dm_jh11_51": ("DM-JH11-51_101-2EC/models/3d/DM-JH11-51_101-2EC-2D-20261212.stp", 1, 0.0, 0.0),
            "dm_jh11_101": ("DM-JH11-51_101-2EC/models/3d/DM-JH11-51_101-2EC-2D-20261212.stp", 1, 0.0, 0.0),
            "dm_jh14_51": ("DM-JH14-51_101-2EC/models/3d/DM-JH14-51_101-2EC-2D-20261212.stp", 1, 15.9, 90.0),
            "dm_jh14_101": ("DM-JH14-51_101-2EC/models/3d/DM-JH14-51_101-2EC-2D-20261212.stp", 1, 15.9, 90.0),
            "dm_jh17_51": ("DM-JH17-51_101-2EC/models/3d/DM-JH17-51_101-2EC-2D-20261212.stp", 1, 19.0, 90.0),
            "dm_jh17_101": ("DM-JH17-51_101-2EC/models/3d/DM-JH17-51_101-2EC-2D-20261212.stp", 1, 19.0, 90.0),
            "dm_jh20_51": ("DM-JH20-51_101-2EC/models/3d/DM-JH20-51_101-2EC-3D-20261127.stp", 1, 43.5, 90.0),
            "dm_jh20_101": ("DM-JH20-51_101-2EC/models/3d/DM-JH20-51_101-2EC-3D-20261127.stp", 1, 43.5, 90.0),
        },
    },
    # Each model is an archive with one STEP file.
    "cubemars": {
        "url": "https://github.com/Darrell-Song/CubeMars",
        "root": "AK Series Robotic Actuator",
        "motors": {
            "ak10_9": ("AK10-9 V3.0 KV60/ak10-9-v3-0-robotic-actuator-3d-drawing.zip", 1, 2.5, 120.0),
            "ak80_64": ("AK80-64 KV80/ak80-64-robotic-actuator-3d-drawing.zip", 1, -8.0, 37.0),
            "ak80_9": ("AK80-9 V3.0 KV100/ak80-9-v3-0-robotic-actuator-3d-drawing.zip", 1, 3.34, 45.0),
            "ak80_8": ("AK80-8 KV60/ak80-8-robotic-actuator-3d-drawing.zip", -1, -40.9, 24.0),
            "ak80_6": ("AK80-6 KV100/ak80-6-robotic-actuator-3d-drawing.zip", -1, -35.5, 157.0),
            "ak70_10": ("AK70-10 KV100/ak70-10-robotic-actuator-3d-drawing.zip", -1, 5.5, -131.0),
            "ak70_9": ("AK70-9 V3.0 KV60/ak70-9-v3-0-robotic-actuator-3d-drawing.zip", -1, -7.0, 44.0),
            "ak60_39": ("AK60-39 V3.0 KV80/ak60-39-v3-0-robotic-actuator-3d-drawing.zip", 1, 32.0, -21.0),
            "ak60_6": ("AK60-6 V3.0 KV80/ak60-6-v3-0-robotic-actuator-3d-drawing.zip", -1, -14.0, -99.0),
            "ak45_36": ("AK45-36 V3.0 KV80/ak45-36-v3-0-kv80-3d-drawing.zip", 1, 34.0, 180.0),
            "ak45_10": ("AK45-10 V3.0 KV75/ak45-10-v3-0-kv75-3d-drawing.zip", -1, -11.5, -135.0),
            "ak40_10": ("AK40-10 V3.0 KV170/ak40-10-v3-0-kv170-3d-drawing.zip", -1, -13.0, 45.0),
        },
    },
}
COLOUR = [0.30, 0.31, 0.33, 1.0]
# linear deflection in mm and angular deflection in rad, from fine to coarse
TESSELLATIONS = [(0.03, 0.20), (0.05, 0.25), (0.08, 0.30), (0.12, 0.40), (0.20, 0.50), (0.30, 0.65), (0.45, 0.80)]
MERGED = (0.20, 0.50)  # the step for a model that stays above the limit at every step


def read_step(path: Path):
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader

    reader = STEPControl_Reader()
    with tempfile.TemporaryDirectory() as scratch:
        if path.suffix == ".gz":  # a file that the maker stores packed
            plain = Path(scratch) / path.stem
            with gzip.open(path, "rb") as packed, open(plain, "wb") as unpacked:
                shutil.copyfileobj(packed, unpacked)
            path = plain
        elif path.suffix == ".zip":  # an archive with one STEP file
            with zipfile.ZipFile(path) as archive:
                member = next(m for m in archive.namelist() if m.lower().endswith((".stp", ".step")))
                plain = Path(scratch) / "model.stp"
                with archive.open(member) as packed, open(plain, "wb") as unpacked:
                    shutil.copyfileobj(packed, unpacked)
            path = plain
        if reader.ReadFile(str(path)) != IFSelect_RetDone:
            raise SystemExit(f"{path}: not a STEP file that can be read")
    reader.TransferRoots()
    return reader.OneShape()


def _static(cls, name):
    """OCP names static methods with a trailing ``_s`` in some versions."""
    return getattr(cls, f"{name}_s", None) or getattr(cls, name)


def tessellate(shape, linear: float, angular: float):
    """Triangles of every face of the shape: vertices (n, 3) in mm, triangles (m, 3), and for each triangle the
    number of its face. The numbers are the same for every tessellation of one shape."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    _static(BRepTools, "Clean")(shape)
    BRepMesh_IncrementalMesh(shape, linear, False, angular, True)
    face_of, triangulation = _static(TopoDS, "Face"), _static(BRep_Tool, "Triangulation")
    verts, tris, owner, offset, number = [], [], [], 0, 0
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = face_of(explorer.Current())
        location = TopLoc_Location()
        mesh = triangulation(face, location)
        if mesh is not None and mesh.NbTriangles():
            move = location.Transformation()
            v = np.empty((mesh.NbNodes(), 3))
            for i in range(1, mesh.NbNodes() + 1):
                p = mesh.Node(i).Transformed(move)
                v[i - 1] = (p.X(), p.Y(), p.Z())
            f = np.array([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)], dtype=np.int64) - 1
            if face.Orientation() == TopAbs_REVERSED:
                f = f[:, ::-1]
            verts.append(v)
            tris.append(f + offset)
            owner.append(np.full(len(f), number))
            offset += len(v)
        number += 1
        explorer.Next()
    return np.vstack(verts), np.vstack(tris), np.concatenate(owner)


def axis_of(shape):
    """The axis of the motor: the direction (0, 1 or 2 for x, y, z) that most of the cylinder area shares and the
    point (in the other two coordinates) that most of that area is centred on."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    face_of, surface_properties = _static(TopoDS, "Face"), _static(BRepGProp, "SurfaceProperties")
    cylinders = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = face_of(explorer.Current())
        surface = BRepAdaptor_Surface(face, True)
        if surface.GetType() == GeomAbs_Cylinder:
            props = GProp_GProps()
            surface_properties(face, props)
            line = surface.Cylinder().Axis()
            at, along = line.Location(), line.Direction()
            cylinders.append((props.Mass(), (at.X(), at.Y(), at.Z()), (along.X(), along.Y(), along.Z())))
        explorer.Next()
    by_direction = {}
    for area, _, along in cylinders:
        k = int(np.argmax(np.abs(along)))
        if abs(along[k]) > 0.999:
            by_direction[k] = by_direction.get(k, 0.0) + area
    k = max(by_direction, key=by_direction.get)
    others = [i for i in range(3) if i != k]
    by_centre = {}
    for area, at, along in cylinders:
        if abs(along[k]) > 0.999:
            key = (round(at[others[0]], 2), round(at[others[1]], 2))
            by_centre[key] = by_centre.get(key, 0.0) + area
    return k, np.array(max(by_centre, key=by_centre.get))


def to_motor_frame(points, axis: int, centre, out: int, mount: float, outlet: float):
    """Points of the file, in mm, in the motor frame: the axis becomes z with the output at +z, the mounting face
    lands on z = 0 and the cable outlet on +x. The move is a rotation and a shift, never a mirror."""
    a, b = [i for i in range(3) if i != axis]  # axis, a, b in cyclic order make a right-handed frame
    if (axis, a, b) not in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
        a, b = b, a
    centre = dict(zip(sorted((a, b)), centre, strict=True))
    x, y, z = points[:, a] - centre[a], points[:, b] - centre[b], points[:, axis] - mount
    if out < 0:  # half a turn about x brings the output to +z
        y, z = -y, -z
        outlet = -outlet
    c, s = math.cos(math.radians(-outlet)), math.sin(math.radians(-outlet))
    return np.column_stack([c * x - s * y, s * x + c * y, z])


def _samples(verts, tris, spacing: float):
    """Points on every triangle about ``spacing`` apart, and the triangle each one lies on."""
    p0, p1, p2 = verts[tris[:, 0]], verts[tris[:, 1]], verts[tris[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(p1 - p0, p2 - p0), axis=1)
    longest = np.sqrt(np.maximum.reduce([((p1 - p0) ** 2).sum(1), ((p2 - p1) ** 2).sum(1), ((p0 - p2) ** 2).sum(1)]))
    splits = np.clip(np.ceil(np.maximum(np.sqrt(2.0 * area), 0.5 * longest) / spacing), 1, 400).astype(int)
    points, owner = [], []
    for n in np.unique(splits):
        idx = np.nonzero(splits == n)[0]
        # the centres of the n * n small triangles of a triangle that is split n times along each side
        i, j = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
        up = (i + j) < n
        down = (i + j) < n - 1
        u = np.concatenate([(i[up] + 1 / 3) / n, (i[down] + 2 / 3) / n])
        v = np.concatenate([(j[up] + 1 / 3) / n, (j[down] + 2 / 3) / n])
        w = 1.0 - u - v
        pts = w[None, :, None] * p0[idx, None, :] + u[None, :, None] * p1[idx, None, :]
        pts = pts + v[None, :, None] * p2[idx, None]
        points.append(pts.reshape(-1, 3))
        owner.append(np.repeat(idx, len(u)))
    return np.vstack(points), np.concatenate(owner)


def seen_faces(verts, tris, owner, pixel=0.7, views=96, depth=0.5):
    """Which faces can be seen from outside. The mesh is drawn as points into a depth picture from ``views``
    directions; a face counts as seen when one of its points is the nearest of its pixel, give or take ``depth``."""
    points, triangle = _samples(verts, tris, pixel / 2.0)
    face = owner[triangle]
    seen = np.zeros(int(owner.max()) + 1, bool)
    golden = math.pi * (3.0 - math.sqrt(5.0))
    for k in range(views):
        h = 1.0 - 2.0 * (k + 0.5) / views
        r = math.sqrt(1.0 - h * h)
        d = np.array([r * math.cos(golden * k), r * math.sin(golden * k), h])
        side = np.cross(d, [0.0, 0.0, 1.0] if abs(h) < 0.9 else [1.0, 0.0, 0.0])
        side /= np.linalg.norm(side)
        up = np.cross(d, side)
        px = np.floor((points @ side) / pixel).astype(np.int64)
        py = np.floor((points @ up) / pixel).astype(np.int64)
        px -= px.min()
        py -= py.min()
        key = px * (int(py.max()) + 1) + py
        far = points @ d
        nearest = np.full(int(key.max()) + 1, np.inf)
        np.minimum.at(nearest, key, far)
        seen[np.unique(face[far <= nearest[key] + depth])] = True
    return seen


def weld(verts, tris):
    """Merge the vertices that the faces share and drop triangles without area."""
    _, first, index = np.unique(np.round(verts, 4), axis=0, return_index=True, return_inverse=True)
    tris = index.ravel()[tris]
    tris = tris[(tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])]
    used = np.unique(tris)
    remap = np.full(len(first), -1)
    remap[used] = np.arange(len(used))
    return verts[first][used], remap[tris]


def convert(path: Path, out: int, mount: float, outlet: float, faces: int):
    """The mesh of one STEP file in the motor frame (mm), and what was done to get it."""
    shape = read_step(path)
    axis, centre = axis_of(shape)
    verts, tris, owner = tessellate(shape, 0.12, 0.40)
    seen = seen_faces(to_motor_frame(verts, axis, centre, out, mount, outlet), tris, owner)
    total = len(tris)
    for linear, angular in TESSELLATIONS:
        verts, tris, owner = tessellate(shape, linear, angular)
        keep = seen[owner]
        if keep.sum() <= faces:
            break
    else:  # a model with many small parts: tessellate at a middle step and merge the vertices that lie close
        linear, angular = MERGED
        verts, tris, owner = tessellate(shape, linear, angular)
        keep = seen[owner]
    v, f = weld(to_motor_frame(verts, axis, centre, out, mount, outlet), tris[keep])
    merged = len(f) > faces
    if merged:
        from robot_bones.importer import decimate

        v, f = decimate(v, f, faces)
    info = {"axis": "xyz"[axis], "centre": centre.tolist(), "deflection": linear, "triangles_all": total}
    info["merged"] = merged
    info["faces_seen"], info["faces_all"] = int(seen.sum()), len(seen)
    return v, f, info


def measure(verts, tris):
    """What the mesh suggests for the three cylinders, in mm. ``steps`` is the outline from the output end to the
    back: [z from, z to, diameter] for each stretch of the axis where the diameter stays the same (the widest
    radius of each 0.5 mm slice; lugs and sockets, which take up little of a slice, are left out). ``flange`` is
    the diameter of the disc that stands highest on the output side, ``top`` how far it stands above the
    mounting face."""
    points = np.vstack([_samples(verts, tris, 0.5)[0], verts])
    r, z = np.hypot(points[:, 0], points[:, 1]), np.round(points[:, 2], 3)
    top, back = float(z.max()), float(z.min())
    steps = []
    for hi in np.arange(np.ceil(top * 2) / 2, back, -0.5):
        inside = r[(z > hi - 0.5) & (z <= hi)]
        if len(inside) < 20:
            continue
        d = 2 * float(np.percentile(inside, 99))
        if steps and abs(d - steps[-1][2]) < 4.0:
            steps[-1][1], steps[-1][2] = max(hi - 0.5, back), max(d, steps[-1][2])
        else:
            steps.append([min(hi, top), max(hi - 0.5, back), d])
    face = np.sort(r[z > top - 0.05])
    gaps = np.flatnonzero(np.diff(face) > 0.8)  # the first ring that the face leaves free ends the output disc
    return {"steps": steps, "top": top, "flange": 2 * float(face[gaps[0]] if len(gaps) else face[-1])}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("source", choices=sorted(SOURCES), help="the maker")
    ap.add_argument("folder", type=Path, help="the folder with the maker's files, as SOURCES describes it")
    ap.add_argument("motors", nargs="*", help="motors to convert (default: all of that maker)")
    ap.add_argument("--faces", type=int, default=24000, help="most triangles in one mesh (default: 24000)")
    ap.add_argument("--measure", action="store_true", help="print the sizes the mesh suggests next to the motor file")
    args = ap.parse_args(argv)

    from robot_bones import skins
    from robot_bones.motors import load_motor_file
    from robot_bones.spec import library_file

    source = SOURCES[args.source]
    done = {}  # two motors can share one file
    for name in args.motors or source["motors"]:
        file, out, mount, outlet = source["motors"][name]
        if (file, out, mount, outlet) not in done:
            done[file, out, mount, outlet] = convert(
                args.folder / source["root"] / file, out, mount, outlet, args.faces
            )
        v, f, info = done[file, out, mount, outlet]
        where = "/".join(part for part in (source["root"], file) if part)
        meta = {"source": f"{source['url']} ({where})", "frame": "motor", "unit": "m"}
        path = skins.write_motor_pack(name, v * 1e-3, f, COLOUR, meta)
        print(
            f"{name:11s} {path.stat().st_size / 1024:6.0f} kB  {len(f):6d} triangles at {info['deflection']} mm"
            f"{', close vertices merged' if info['merged'] else ''}"
            f"  (faces seen {info['faces_seen']} of {info['faces_all']}, axis {info['axis']} at {info['centre']})"
        )
        if args.measure:
            g, m = load_motor_file(library_file("motors", f"{name}.yaml")).geometry, measure(v, f)
            outline = ", ".join(f"Ø{d:.1f} from {z0:.1f} to {z1:.1f}" for z0, z1, d in m["steps"])
            print(f"           mesh: output disc Ø{m['flange']:.1f} stands {m['top']:.1f} above the mounting face")
            print(f"                 outline {outline}")
            print(
                f"           file: flange Ø{g['d_flange']:g} x {g['h_flange']:g},"
                f" body Ø{g['d_body']:g} x {g['h_body']:g}, back Ø{g['d_back']:g} x {g['h_back']:g}"
            )
    return 0


if __name__ == "__main__":
    sys.exit(main())
