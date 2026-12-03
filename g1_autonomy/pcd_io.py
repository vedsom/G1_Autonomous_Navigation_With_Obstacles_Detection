"""Minimal PCD reader/writer (ascii + binary) using only numpy.

`binary_compressed` (LZF) is intentionally not supported; convert first with
`pcl_convert_pcd_ascii_binary in.pcd out.pcd 1` (or re-save from Open3D/PCL as binary).
"""
import numpy as np

_TYPES = {("F", 4): "f4", ("F", 8): "f8",
          ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4", ("U", 8): "u8",
          ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4", ("I", 8): "i8"}


class PCD:
    """Holds points as float32 xyz plus optional per-point intensity."""

    def __init__(self, xyz, intensity=None, fields=None):
        self.xyz = np.ascontiguousarray(xyz, dtype=np.float32)
        self.intensity = None if intensity is None else np.ascontiguousarray(intensity, dtype=np.float32)
        self.fields = fields or []

    def __len__(self):
        return self.xyz.shape[0]

    def subset(self, mask_or_idx):
        inten = None if self.intensity is None else self.intensity[mask_or_idx]
        return PCD(self.xyz[mask_or_idx], inten, self.fields)


def _read_header(f):
    header = {}
    while True:
        line = f.readline()
        if not line:
            raise ValueError("unexpected EOF in PCD header")
        line = line.decode("ascii", errors="replace").strip()
        if not line or line.startswith("#"):
            continue
        key, _, rest = line.partition(" ")
        header[key.upper()] = rest.strip()
        if key.upper() == "DATA":
            return header


def read_pcd(path):
    with open(path, "rb") as f:
        h = _read_header(f)
        fields = h["FIELDS"].split()
        sizes = [int(s) for s in h["SIZE"].split()]
        types = h["TYPE"].split()
        counts = [int(c) for c in h.get("COUNT", " ".join("1" * len(fields))).split()]
        n = int(h["POINTS"]) if "POINTS" in h else int(h["WIDTH"]) * int(h["HEIGHT"])
        mode = h["DATA"].lower()

        names, formats = [], []
        for name, size, typ, cnt in zip(fields, sizes, types, counts):
            fmt = _TYPES[(typ, size)]
            if cnt == 1:
                names.append(name)
                formats.append(fmt)
            else:
                for i in range(cnt):
                    names.append("%s_%d" % (name, i))
                    formats.append(fmt)
        dtype = np.dtype({"names": names, "formats": formats})

        if mode == "ascii":
            arr = np.loadtxt(f, dtype=np.float64, ndmin=2, max_rows=n)
            cols = {nm: arr[:, i] for i, nm in enumerate(names)}
        elif mode == "binary":
            arr = np.frombuffer(f.read(n * dtype.itemsize), dtype=dtype, count=n)
            cols = {nm: arr[nm] for nm in names}
        else:
            raise ValueError("DATA %s not supported; convert to ascii or binary first" % mode)

    for ax in ("x", "y", "z"):
        if ax not in cols:
            raise ValueError("PCD has no '%s' field" % ax)
    xyz = np.stack([cols["x"], cols["y"], cols["z"]], axis=1).astype(np.float32)
    inten = cols["intensity"].astype(np.float32) if "intensity" in cols else None
    ok = np.isfinite(xyz).all(axis=1)
    if not ok.all():
        xyz = xyz[ok]
        inten = None if inten is None else inten[ok]
    return PCD(xyz, inten, fields)


def write_pcd(path, pcd, binary=True):
    n = len(pcd)
    has_i = pcd.intensity is not None
    fields = "x y z intensity" if has_i else "x y z"
    k = 4 if has_i else 3
    header = ("# .PCD v0.7 - Point Cloud Data file format\n"
              "VERSION 0.7\nFIELDS %s\nSIZE %s\nTYPE %s\nCOUNT %s\n"
              "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA %s\n"
              % (fields, " ".join(["4"] * k), " ".join(["F"] * k), " ".join(["1"] * k),
                 n, n, "binary" if binary else "ascii"))
    cols = [pcd.xyz[:, 0], pcd.xyz[:, 1], pcd.xyz[:, 2]]
    if has_i:
        cols.append(pcd.intensity)
    arr = np.stack(cols, axis=1).astype("<f4")
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        if binary:
            f.write(arr.tobytes())
        else:
            np.savetxt(f, arr, fmt="%.5f")
