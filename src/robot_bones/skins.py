"""Appearance meshes ("skins") of existing robots, attached to the parametric links.

A skin only fits while the robot's parameters equal the vendor robot's, because the
meshes are rigidly attached to link frames that the parameters move.

Pack file ``skins/<robot>.rgsk`` (little endian):
  b"RGSK", uint32 version (2), uint32 json_len, json (padded to 4 bytes), blob
  json = {links: {link: [{mesh, pos, quat, rgba}]}, meshes: [{name, nv, nf, pos_off, idx_off, idx32, min, size}]}
  blob = per mesh: uint16 positions (0..65535 across the bounding box min..min+size, metres),
         then uint16/uint32 triangle indices; both padded to 4 bytes. Normals are computed by the reader.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np

from .spec import LIBRARY_DIR, library_dirs, library_file

SKINS_DIR = LIBRARY_DIR / "skins"
MAGIC = b"RGSK"


def _pad4(b: bytes) -> bytes:
    return b + b"\0" * ((-len(b)) % 4)


def pack_path(name: str) -> Path:
    """Where the skin pack of a robot is, or where a new one is written."""
    return library_file("skins", f"{name}.rgsk") or library_dirs("skins")[0] / f"{name}.rgsk"


def has_skin(name: str) -> bool:
    return pack_path(name).is_file()


def read_pack(name: str) -> bytes | None:
    p = pack_path(name)
    return p.read_bytes() if p.is_file() else None


def write_pack(name: str, links: dict, meshes: list, meta: dict | None = None) -> Path:
    """``meshes``: list of {name, verts (nv,3) float metres, faces (nf,3) int}."""
    p = library_dirs("skins")[0] / f"{name}.rgsk"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(pack_bytes(name, links, meshes, meta))
    return p


def repack(name: str, max_faces: int) -> bytes:
    """The pack of ``name`` simplified to about ``max_faces`` triangles (for the hosted read-only page)."""
    from .importer import decimate

    manifest, meshes = load_pack(name)
    total = sum(len(m["faces"]) for m in meshes)
    if total > max_faces:
        for m in meshes:
            m["verts"], m["faces"] = decimate(
                m["verts"], np.asarray(m["faces"], np.int64), max(150, int(max_faces * len(m["faces"]) / total))
            )
    return pack_bytes(name, manifest["links"], meshes)


def pack_bytes(name: str, links: dict, meshes: list, meta: dict | None = None) -> bytes:
    blob = bytearray()
    entries = []
    for m in meshes:
        v = np.asarray(m["verts"], dtype=float)
        lo = v.min(0)
        size = np.maximum(v.max(0) - lo, 1e-9)
        q = np.round((v - lo) / size * 65535.0).astype("<u2")
        f = np.asarray(m["faces"])
        idx32 = len(v) > 65535
        fi = np.ascontiguousarray(f, dtype="<u4" if idx32 else "<u2")
        e = {
            "name": m["name"],
            "nv": int(len(v)),
            "nf": int(len(f)),
            "idx32": bool(idx32),
            "min": [float(x) for x in lo],
            "size": [float(x) for x in size],
        }
        e["pos_off"] = len(blob)
        blob += _pad4(q.tobytes())
        e["idx_off"] = len(blob)
        blob += _pad4(fi.tobytes())
        entries.append(e)
    manifest = {"robot": name, "links": links, "meshes": entries, **(meta or {})}
    js = json.dumps(manifest, ensure_ascii=False).encode("utf-8")
    js += b" " * ((-len(js)) % 4)
    return MAGIC + struct.pack("<II", 2, len(js)) + js + bytes(blob)


def load_pack(name: str):
    return _unpack(read_pack(name))


def load_motor_pack(name: str):
    """The appearance mesh of a motor as ``(manifest, meshes)``, like :func:`load_pack`."""
    return _unpack(read_motor_pack(name))


def _unpack(data: bytes | None):
    if data is None:
        return None, None
    assert data[:4] == MAGIC, "not a skin pack"
    _, jl = struct.unpack("<II", data[4:12])
    manifest = json.loads(data[12 : 12 + jl].decode("utf-8").rstrip("\0 "))
    blob = memoryview(data)[12 + jl :]
    meshes = []
    for e in manifest["meshes"]:
        q = np.frombuffer(blob, dtype="<u2", count=e["nv"] * 3, offset=e["pos_off"]).reshape(-1, 3)
        v = q / 65535.0 * np.array(e["size"]) + np.array(e["min"])
        f = np.frombuffer(blob, dtype="<u4" if e["idx32"] else "<u2", count=e["nf"] * 3, offset=e["idx_off"]).reshape(
            -1, 3
        )
        meshes.append({"name": e["name"], "verts": v, "faces": f})
    return manifest, meshes


def motor_pack_path(name: str) -> Path:
    """Where the appearance mesh of a motor is, or where a new one is written."""
    return library_file("motor_skins", f"{name}.rgsk") or library_dirs("motor_skins")[0] / f"{name}.rgsk"


def has_motor_skin(name: str) -> bool:
    return motor_pack_path(name).is_file()


def read_motor_pack(name: str) -> bytes | None:
    p = motor_pack_path(name)
    return p.read_bytes() if p.is_file() else None


def write_motor_pack(name: str, verts, faces, rgba, meta: dict | None = None) -> Path:
    """Write the appearance mesh of a motor: one mesh in the motor frame (origin at the centre of the mounting
    face, +z towards the output, +x towards the cable outlet), ``verts`` (nv, 3) in metres. The pack has the
    format of a robot skin with the one link ``motor``."""
    p = library_dirs("motor_skins")[0] / f"{name}.rgsk"
    p.parent.mkdir(parents=True, exist_ok=True)
    links = {"motor": [{"mesh": 0, "pos": [0, 0, 0], "quat": [1, 0, 0, 0], "rgba": [float(c) for c in rgba]}]}
    p.write_bytes(pack_bytes(name, links, [{"name": name, "verts": verts, "faces": faces}], meta))
    return p


def _write_obj(path: Path, m: dict):
    v, f = m["verts"], np.asarray(m["faces"], dtype=np.int64) + 1
    with open(path, "w") as fh:
        fh.write("# written by robot_bones from a vendor appearance mesh (simplified)\n")
        np.savetxt(fh, v, fmt="v %.6f %.6f %.6f")
        np.savetxt(fh, f, fmt="f %d %d %d")


def skin_for_mjcf(name: str, out_dir: Path) -> dict | None:
    """Write the pack's meshes as OBJ files next to an exported model and return
    {link: [{mesh, file, pos, quat, rgba}]} for mjcf.build(skin=...)."""
    manifest, meshes = load_pack(name)
    if manifest is None:
        return None
    mdir = Path(out_dir) / "meshes"
    mdir.mkdir(parents=True, exist_ok=True)
    files = []
    for i, m in enumerate(meshes):
        fn = mdir / f"{name}_{i:03d}.obj"
        if not fn.exists():
            _write_obj(fn, m)
        files.append(fn)
    out = {}
    for link, items in manifest["links"].items():
        out[link] = [
            {
                "mesh": f"{name}_skin_{it['mesh']:03d}",
                "file": files[it["mesh"]].resolve(),
                "pos": it["pos"],
                "quat": it["quat"],
                "rgba": it.get("rgba", [0.7, 0.7, 0.7, 1]),
            }
            for it in items
        ]
    return out
