"""
3D flight replay for the AFS Flight Data Viewer.

Plays a nav log back as a 3D rocket flying over the ground: position from north_m / east_m /
alt_m, attitude from the qw..qz quaternion (IMU axes -> north-east-down). The default scene is a
blank floor under a sky. Give a launch site (latitude, longitude) to replace the floor with real
terrain: elevation from the AWS Terrain Tiles (Terrarium) and satellite / street-map imagery,
cached on disk after the first download.

The scene itself lives in flight_3d.qml (Qt Quick 3D); this module feeds it data.
"""
from __future__ import annotations

import hashlib
import math
import os
import re

import numpy as np
from PySide6 import QtCore, QtGui, QtNetwork, QtWidgets
from PySide6.QtQml import QmlElement
from PySide6.QtQuick import QQuickWindow, QSGRendererInterface
from PySide6.QtQuick3D import QQuick3DGeometry
from PySide6.QtQuickWidgets import QQuickWidget

Qt = QtCore.Qt
HERE = os.path.dirname(os.path.abspath(__file__))

QML_IMPORT_NAME = "AFS"
QML_IMPORT_MAJOR_VERSION = 1

STATE_NAMES = {0: "Launchpad", 1: "Powered ascent", 2: "Cruising", 3: "Descent", 4: "Landed"}
STATE_RGBA = {0: (0.62, 0.62, 0.6, 1), 1: (1.0, 0.45, 0.18, 1), 2: (0.2, 0.55, 1.0, 1),
              3: (0.66, 0.48, 1.0, 1), 4: (0.62, 0.62, 0.6, 1)}
SPEEDS = [0.05, 0.1, 0.25, 0.5, 1, 2, 5, 10, 25, 100]
CAMERAS = ["Chase", "Overview", "Ground observer", "Onboard"]
PATH_POINTS = 6000          # max vertices in the drawn flight path

# Tile sources. Imagery: (label, url template, attribution, max zoom)
ELEV_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
ELEV_MAX_Z = 14
IMAGERY = {
    "satellite": ("Satellite", "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
                  "MapServer/tile/{z}/{y}/{x}", "Imagery © Esri, Maxar, Earthstar Geographics", 18),
    "street": ("Street map", "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
               "Map © OpenStreetMap contributors", 18),
    "relief": ("Shaded relief (elevation only)", None, "", 0),
}
USER_AGENT = b"AFS-FlightViewer/1.0 (Qt)"


# ----------------------------------------------------------------------------------------------
# Quaternion helpers (w, x, y, z), Hamilton convention, rotating body vectors into the frame
# ----------------------------------------------------------------------------------------------
def qmul(a, b):
    aw, ax, ay, az = np.moveaxis(np.asarray(a, float), -1, 0)
    bw, bx, by, bz = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def mat_to_quat(m):
    m = np.asarray(m, float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def qrotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


# NED -> scene (x = east, y = up, z = south)
Q_SCENE_FROM_NED = mat_to_quat([[0, 1, 0], [0, 0, -1], [-1, 0, 0]])


# ----------------------------------------------------------------------------------------------
# Geometry fed from Python into QML
# ----------------------------------------------------------------------------------------------
@QmlElement
class MeshGeometry(QQuick3DGeometry):
    """Triangles or lines from numpy arrays (positions, optional normals / uv / rgba colors)."""

    def set_mesh(self, pos, normal=None, uv=None, color=None, index=None, mode="triangles"):
        A = QQuick3DGeometry.Attribute
        self.clear()
        pos = np.asarray(pos, np.float32).reshape(-1, 3)
        if len(pos) == 0:
            self.setVertexData(QtCore.QByteArray())
            self.update()
            return
        parts, offset = [pos], 12
        self.addAttribute(A.Semantic.PositionSemantic, 0, A.ComponentType.F32Type)
        for arr, width, sem in ((normal, 3, A.Semantic.NormalSemantic), (uv, 2, A.Semantic.TexCoord0Semantic),
                                (color, 4, A.Semantic.ColorSemantic)):
            if arr is not None:
                parts.append(np.asarray(arr, np.float32).reshape(-1, width))
                self.addAttribute(sem, offset, A.ComponentType.F32Type)
                offset += width * 4
        data = np.ascontiguousarray(np.hstack(parts), np.float32)
        self.setStride(offset)
        self.setVertexData(QtCore.QByteArray(data.tobytes()))
        if index is not None:
            self.addAttribute(A.Semantic.IndexSemantic, 0, A.ComponentType.U32Type)
            self.setIndexData(QtCore.QByteArray(np.ascontiguousarray(index, np.uint32).tobytes()))
        P = QQuick3DGeometry.PrimitiveType
        self.setPrimitiveType({"triangles": P.Triangles, "lines": P.Lines, "strip": P.LineStrip}[mode])
        lo, hi = pos.min(axis=0), pos.max(axis=0)
        self.setBounds(QtGui.QVector3D(*map(float, lo)), QtGui.QVector3D(*map(float, hi)))
        self.update()


def grid_indices(rows, cols):
    """Two triangles per cell of a rows x cols vertex grid (row-major)."""
    r, c = np.meshgrid(np.arange(rows - 1), np.arange(cols - 1), indexing="ij")
    a = (r * cols + c).ravel()
    b, cc, d = a + cols, a + 1, a + cols + 1
    return np.column_stack([a, b, cc, cc, b, d]).ravel()


def lathe(ys, rs, segs=40):
    """Surface of revolution about +y from a profile r(y). Returns pos, normal, index."""
    ys, rs = np.asarray(ys, float), np.asarray(rs, float)
    th = np.linspace(0, 2 * np.pi, segs + 1)
    dr = np.gradient(rs, ys) if len(ys) > 2 else np.full_like(rs, (rs[-1] - rs[0]) / (ys[-1] - ys[0]))
    nr, ny = 1 / np.sqrt(1 + dr ** 2), -dr / np.sqrt(1 + dr ** 2)
    R, T = np.meshgrid(rs, th, indexing="ij")
    Y = np.repeat(ys[:, None], len(th), axis=1)
    pos = np.stack([R * np.cos(T), Y, R * np.sin(T)], -1).reshape(-1, 3)
    NR = np.repeat(nr[:, None], len(th), 1)
    nrm = np.stack([NR * np.cos(T), np.repeat(ny[:, None], len(th), 1), NR * np.sin(T)], -1).reshape(-1, 3)
    return pos, nrm, grid_indices(len(ys), len(th))


def disc(y, r, normal_y, segs=40):
    th = np.linspace(0, 2 * np.pi, segs + 1)
    pos = np.vstack([[0, y, 0], np.column_stack([r * np.cos(th), np.full_like(th, y), r * np.sin(th)])])
    nrm = np.tile([0, normal_y, 0], (len(pos), 1))
    idx = np.column_stack([np.zeros(segs), np.arange(1, segs + 1), np.arange(2, segs + 2)]).ravel()
    return pos, nrm, idx


def merge(*meshes):
    P, N, I, off = [], [], [], 0
    for p, n, i in meshes:
        P.append(p)
        N.append(n)
        I.append(np.asarray(i) + off)
        off += len(p)
    return np.vstack(P), np.vstack(N), np.concatenate(I)


def box(corners):
    """Flat-shaded hexahedron from 8 corners (0-3 one face, 4-7 the opposite face, same order)."""
    c = np.asarray(corners, float)
    faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    center = c.mean(axis=0)
    P, N, I = [], [], []
    for f in faces:
        q = c[list(f)]
        n = np.cross(q[1] - q[0], q[2] - q[0])
        if np.linalg.norm(n) < 1e-12:
            n = np.cross(q[2] - q[0], q[3] - q[0])
        n /= np.linalg.norm(n)
        if np.dot(n, q.mean(axis=0) - center) < 0:
            n = -n
        base = len(P) * 4
        P.append(q)
        N.append(np.tile(n, (4, 1)))
        I.append([base, base + 1, base + 2, base, base + 2, base + 3])
    return np.vstack(P), np.vstack(N), np.concatenate(I)


def rocket_meshes(length, diameter):
    """Body, nose, fins (+x fin separate) and flame, nose along +y, tail at y = 0."""
    R = diameter / 2
    ln = min(5 * R * 2, length * 0.35)               # tangent-ogive nose, ~5 calibers
    lb = length - ln
    body = merge(lathe([0, lb], [R, R]), disc(0, R, -1))
    rho = (R * R + ln * ln) / (2 * R)
    x = np.linspace(0, ln, 28)                         # 0 at the base of the nose, ln at the tip
    r = np.sqrt(np.maximum(rho ** 2 - x ** 2, 0)) + R - rho
    r[-1] = 0
    nose = lathe(lb + x, r)
    cr, ct, span = min(2.2 * diameter, length * 0.2), min(0.9 * diameter, length * 0.1), 1.1 * diameter
    thick = max(0.004, diameter * 0.06)
    fins = []
    for k in range(4):
        phi = k * np.pi / 2                            # fins at +x, +z, -x, -z (board axes)
        e = np.array([np.cos(phi), 0, np.sin(phi)])    # radial
        tn = np.array([-np.sin(phi), 0, np.cos(phi)]) * thick / 2
        y = np.array([0, 1.0, 0])
        # trapezoid: root chord along the body from the tail, swept leading edge, tip flush with the tail
        pts = [R * 0.98 * e, R * 0.98 * e + cr * y, (R + span) * e + ct * y, (R + span) * e]
        fins.append(box([p - tn for p in pts] + [p + tn for p in pts]))
    flame_y = np.linspace(0, -length * 0.45, 16)
    flame_r = R * 0.75 * np.sqrt(np.linspace(1, 0, 16)) * (1 + 0.15 * np.sin(np.linspace(0, 3, 16)))
    flame = lathe(flame_y, flame_r, segs=24)
    return dict(body=body, nose=nose, fin1=fins[0], fin=merge(*fins[1:]), flame=flame)


# ----------------------------------------------------------------------------------------------
# Flight track: positions and attitude in scene coordinates, sampled at any time
# ----------------------------------------------------------------------------------------------
class Track:
    ALT_COLS = ("alt_m", "baro_alt_m")
    STATE_COLS = ("flight_state", "state")

    def __init__(self, ds):
        self.ds = ds
        df = ds.df
        n = ds.n
        zeros = np.zeros(n)
        self.alt_col = next((c for c in self.ALT_COLS if c in df), None)
        self.has_pos = self.alt_col is not None or ("north_m" in df and "east_m" in df)
        self.has_att = all(c in df for c in ("qw", "qx", "qy", "qz"))
        N = ds.array("north_m") if "north_m" in df else zeros
        E = ds.array("east_m") if "east_m" in df else zeros
        U = ds.array(self.alt_col) if self.alt_col else zeros
        t = ds.time
        good = np.isfinite(t) & np.isfinite(N) & np.isfinite(E) & np.isfinite(U)
        if self.has_att:
            q = np.column_stack([ds.array(c) for c in ("qw", "qx", "qy", "qz")])
            norm = np.linalg.norm(q, axis=1)
            good &= np.isfinite(norm) & (norm > 0.5)
        self.rows = np.flatnonzero(good)
        self.t = t[self.rows]
        self.p = np.column_stack([E, U, -N])[self.rows]
        if self.has_att:
            q = q[self.rows] / norm[self.rows, None]
            q = qmul(Q_SCENE_FROM_NED, q)
            if len(q) > 1:   # keep neighbours on the same hemisphere so blending is smooth
                flip = np.cumprod(np.where(np.einsum("ij,ij->i", q[1:], q[:-1]) < 0, -1.0, 1.0))
                q[1:] *= flip[:, None]
        else:
            q = np.tile([1.0, 0, 0, 0], (len(self.rows), 1))
        self.q = q
        sc = next((c for c in self.STATE_COLS if c in df), None)
        self.state = np.nan_to_num(ds.array(sc)[self.rows], nan=-1).astype(int) if sc else None

        # decimated path (keeps every state change so path colours switch in the right place)
        n = len(self.t)
        k = max(1, n // PATH_POINTS)
        keep = np.arange(0, n, k)
        if self.state is not None and n > 1:
            keep = np.union1d(keep, np.flatnonzero(np.diff(self.state)) + 1)
        self.dec = np.union1d(keep, [n - 1]) if n else keep
        rgba = np.array([STATE_RGBA.get(s, (0.85, 0.85, 0.85, 1)) for s in
                         (self.state[self.dec] if self.state is not None else np.zeros(len(self.dec), int))])
        self.dec_rgba = rgba.reshape(-1, 4)

    @property
    def empty(self):
        return len(self.t) == 0

    def span(self):
        return (float(self.t[0]), float(self.t[-1])) if len(self.t) else (0.0, 0.0)

    def locate(self, t):
        """Index i and blend f so that sample = (1-f) * [i] + f * [i+1]."""
        n = len(self.t)
        if n < 2:
            return 0, 0.0
        i = int(np.clip(np.searchsorted(self.t, t, "right") - 1, 0, n - 2))
        t0, t1 = self.t[i], self.t[i + 1]
        f = float(np.clip((t - t0) / (t1 - t0), 0, 1)) if t1 > t0 else 0.0
        return i, f

    def sample(self, t):
        i, f = self.locate(t)
        if len(self.t) < 2:
            return self.p[0], self.q[0], 0
        p = self.p[i] * (1 - f) + self.p[i + 1] * f
        q = self.q[i] * (1 - f) + self.q[i + 1] * f
        q /= np.linalg.norm(q)
        return p, q, (i if f < 0.5 else i + 1)

    def events(self):
        """[(label, t)] for launch, burnout, apogee, landing."""
        ev = []
        if self.empty:
            return ev
        if self.state is not None:
            st, t = self.state, self.t
            for label, cond in (("Launch", st >= 1), ("Burnout", st >= 2), ("Landing", st == 4)):
                idx = np.flatnonzero(cond & (st <= 4))
                if len(idx):
                    ev.append((label, float(t[idx[0]])))
            fl = np.flatnonzero((st >= 1) & (st <= 3))
            seg = fl if len(fl) else np.arange(len(t))
        else:
            seg = np.arange(len(self.t))
        i = seg[int(np.argmax(self.p[seg, 1]))]
        ev.append(("Apogee", float(self.t[i])))
        return sorted(ev, key=lambda e: e[1])

    def robust_extent(self, idx=None):
        """Bounds that ignore the wildest 0.5 % of points (EKF divergence would dwarf the flight)."""
        p = self.p if idx is None else self.p[idx]
        if not len(p):
            return np.zeros(3), np.zeros(3)
        return np.percentile(p, 0.5, axis=0), np.percentile(p, 99.5, axis=0)


# ----------------------------------------------------------------------------------------------
# Terrain: elevation + imagery tiles around a launch site
# ----------------------------------------------------------------------------------------------
def meters_per_degree(lat):
    phi = math.radians(lat)
    m_lat = 111132.954 - 559.822 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    m_lon = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return m_lat, m_lon


def world_px(lat, lon, z):
    """Global Web-Mercator pixel coordinates at zoom z (256 px tiles)."""
    n = 256.0 * (2 ** z)
    lat = np.clip(lat, -85.05, 85.05)
    x = (np.asarray(lon) + 180.0) / 360.0 * n
    y = (1 - np.arcsinh(np.tan(np.radians(lat))) / np.pi) / 2 * n
    return x, y


def zoom_for(lat, span_m, pixels, zmax):
    mpp = span_m / pixels
    z = int(math.floor(math.log2(156543.03 * max(math.cos(math.radians(lat)), 0.05) / mpp)))
    return max(1, min(zmax, z))


def tile_range(lat0, lon0, radius, z):
    m_lat, m_lon = meters_per_degree(lat0)
    dlat, dlon = radius / m_lat, radius / m_lon
    x0, y0 = world_px(lat0 + dlat, lon0 - dlon, z)
    x1, y1 = world_px(lat0 - dlat, lon0 + dlon, z)
    return int(x0 // 256), int(y0 // 256), int(x1 // 256), int(y1 // 256)


def image_to_rgb(img: QtGui.QImage) -> np.ndarray:
    img = img.convertToFormat(QtGui.QImage.Format.Format_RGB32)
    w, h = img.width(), img.height()
    a = np.frombuffer(img.constBits(), np.uint8, count=img.sizeInBytes()).reshape(h, img.bytesPerLine())
    a = a[:, : w * 4].reshape(h, w, 4)
    return a[..., [2, 1, 0]].astype(np.float64)     # BGRA in memory -> RGB


def bilinear(img, x, y):
    h, w = img.shape[:2]
    x = np.clip(x, 0, w - 1.001)
    y = np.clip(y, 0, h - 1.001)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    return (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy)
            + img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)


class Terrain:
    """Height grid (metres above the pad) over [-R, R] east and north of the pad."""

    def __init__(self, lat, lon, radius, heights, pad_elev, texture, attribution):
        self.lat, self.lon, self.R = lat, lon, radius
        self.h = heights                 # (G, G); row 0 = north edge, col 0 = west edge
        self.pad_elev = pad_elev
        self.texture = texture
        self.attribution = attribution

    def height_at(self, x, z):
        """Ground height under scene points (x = east, z = south)."""
        G = self.h.shape[0]
        col = (np.asarray(x) + self.R) / (2 * self.R) * (G - 1)
        row = (np.asarray(z) + self.R) / (2 * self.R) * (G - 1)
        inside = (col >= 0) & (col <= G - 1) & (row >= 0) & (row <= G - 1)
        return np.where(inside, bilinear(self.h, col, row), np.nan)

    def mesh(self):
        G = self.h.shape[0]
        s = np.linspace(-self.R, self.R, G)
        X, Z = np.meshgrid(s, s)                          # rows: z from -R (north) to +R (south)
        Y = self.h
        d = s[1] - s[0]
        dYdz, dYdx = np.gradient(Y, d, d)
        nrm = np.stack([-dYdx, np.ones_like(Y), -dYdz], -1)
        nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
        # Qt Quick 3D samples images with v = 0 at the bottom row, so north (z = -R) is v = 1
        uv = np.stack([(X + self.R) / (2 * self.R), (self.R - Z) / (2 * self.R)], -1)
        pos = np.stack([X, Y, Z], -1)
        return pos.reshape(-1, 3), nrm.reshape(-1, 3), uv.reshape(-1, 2), grid_indices(G, G)


class TerrainLoader(QtCore.QObject):
    """Downloads (or reads from the disk cache) the tiles around a site and builds a Terrain."""
    done = QtCore.Signal(object)
    failed = QtCore.Signal(str)
    progress = QtCore.Signal(str)

    GRID = 201

    def __init__(self, parent=None):
        super().__init__(parent)
        self.nam = QtNetwork.QNetworkAccessManager(self)
        base = QtCore.QStandardPaths.writableLocation(QtCore.QStandardPaths.StandardLocation.CacheLocation)
        self.cache = os.path.join(base or os.path.join(HERE, ".cache"), "afs_tiles")
        os.makedirs(self.cache, exist_ok=True)
        self.job = 0
        self.replies = []

    def cancel(self):
        self.job += 1
        for r in self.replies:
            try:
                r.abort()
            except RuntimeError:
                pass
        self.replies = []

    def load(self, lat, lon, radius, imagery):
        self.cancel()
        job = self.job
        self.req = dict(lat=lat, lon=lon, R=radius, imagery=imagery)
        ze = zoom_for(lat, 2 * radius, 256, ELEV_MAX_Z)
        plan = {"elev": (ze, ELEV_URL)}
        _, url, _, zmax = IMAGERY.get(imagery, IMAGERY["relief"])
        if url:
            zi = zoom_for(lat, 2 * radius, 2048, zmax)
            while zi > 1:
                x0, y0, x1, y1 = tile_range(lat, lon, radius, zi)
                if (x1 - x0 + 1) * (y1 - y0 + 1) <= 64:
                    break
                zi -= 1
            plan["img"] = (zi, url)
        self.plan = plan
        self.tiles = {}            # (kind, x, y) -> QImage or None
        self.pending = 0
        self.errors = []
        for kind, (z, url) in plan.items():
            x0, y0, x1, y1 = tile_range(lat, lon, radius, z)
            for ty in range(y0, y1 + 1):
                for tx in range(x0, x1 + 1):
                    path = os.path.join(self.cache, kind if kind == "elev" else imagery, str(z), str(tx), f"{ty}.img")
                    img = QtGui.QImage(path) if os.path.exists(path) else QtGui.QImage()
                    if not img.isNull():
                        self.tiles[(kind, tx, ty)] = img
                        continue
                    self.pending += 1
                    req = QtNetwork.QNetworkRequest(QtCore.QUrl(url.format(z=z, x=tx, y=ty)))
                    req.setRawHeader(b"User-Agent", USER_AGENT)
                    req.setTransferTimeout(20000)
                    reply = self.nam.get(req)
                    self.replies.append(reply)
                    reply.finished.connect(lambda r=reply, k=kind, x=tx, y=ty, p=path, j=job:
                                           self._got(r, k, x, y, p, j))
        self.total = self.pending
        if self.pending == 0:
            QtCore.QTimer.singleShot(0, lambda: self._finish(job))
        else:
            self.progress.emit(f"Downloading terrain… 0 / {self.total} tiles")

    def _got(self, reply, kind, tx, ty, path, job):
        reply.deleteLater()
        if job != self.job:
            return
        if reply in self.replies:
            self.replies.remove(reply)
        img = QtGui.QImage()
        if reply.error() == QtNetwork.QNetworkReply.NetworkError.NoError:
            data = bytes(reply.readAll())
            img = QtGui.QImage.fromData(data)
            if not img.isNull():
                os.makedirs(os.path.dirname(path), exist_ok=True)
                try:
                    with open(path, "wb") as f:
                        f.write(data)
                except OSError:
                    pass
        else:
            self.errors.append(reply.errorString())
        self.tiles[(kind, tx, ty)] = None if img.isNull() else img
        self.pending -= 1
        self.progress.emit(f"Downloading terrain… {self.total - self.pending} / {self.total} tiles")
        if self.pending == 0:
            self._finish(job)

    def _mosaic(self, kind):
        z, _ = self.plan[kind]
        x0, y0, x1, y1 = tile_range(self.req["lat"], self.req["lon"], self.req["R"], z)
        img = QtGui.QImage((x1 - x0 + 1) * 256, (y1 - y0 + 1) * 256, QtGui.QImage.Format.Format_RGB32)
        img.fill(QtGui.QColor("#808080") if kind == "img" else QtGui.QColor(128, 0, 0))   # 128,0,0 = sea level
        missing = 0
        p = QtGui.QPainter(img)
        for ty in range(y0, y1 + 1):
            for tx in range(x0, x1 + 1):
                t = self.tiles.get((kind, tx, ty))
                if t is None:
                    missing += 1
                    continue
                p.drawImage(QtCore.QRect((tx - x0) * 256, (ty - y0) * 256, 256, 256), t)
        p.end()
        return img, z, x0 * 256, y0 * 256, missing, (x1 - x0 + 1) * (y1 - y0 + 1)

    def _finish(self, job):
        if job != self.job:
            return
        lat, lon, R = self.req["lat"], self.req["lon"], self.req["R"]
        try:
            img, z, ox, oy, missing, count = self._mosaic("elev")
            if missing == count:
                why = self.errors[0] if self.errors else "no tiles"
                self.failed.emit(f"Couldn't download elevation data ({why}).")
                return
            rgb = image_to_rgb(img)
            elev = rgb[..., 0] * 256 + rgb[..., 1] + rgb[..., 2] / 256 - 32768
            m_lat, m_lon = meters_per_degree(lat)
            G = self.GRID
            s = np.linspace(-R, R, G)
            E, Nn = np.meshgrid(s, -s)                    # row 0 = north
            px, py = world_px(lat + Nn / m_lat, lon + E / m_lon, z)
            h = bilinear(elev, px - ox - 0.5, py - oy - 0.5)
            cx, cy = world_px(lat, lon, z)
            pad = float(bilinear(elev, np.array([cx - ox - 0.5]), np.array([cy - oy - 0.5]))[0])
            h = h - pad
            attribution = "Elevation: AWS Terrain Tiles (Mapzen)"
            texture, note = None, ""
            if "img" in self.plan:
                timg, zi, iox, ioy, imiss, icount = self._mosaic("img")
                if imiss < icount:
                    ax, ay = world_px(lat + R / m_lat, lon - R / m_lon, zi)
                    bx, by = world_px(lat - R / m_lat, lon + R / m_lon, zi)
                    rect = QtCore.QRectF(ax - iox, ay - ioy, bx - ax, by - ay).toAlignedRect()
                    crop = timg.copy(rect)
                    size = min(4096, max(crop.width(), crop.height()))
                    texture = crop.scaled(size, size, Qt.AspectRatioMode.IgnoreAspectRatio,
                                          Qt.TransformationMode.SmoothTransformation)
                    attribution = IMAGERY[self.req["imagery"]][2] + "  ·  " + attribution
                    if imiss:
                        note = f"{imiss} of {icount} imagery tiles missing"
                else:
                    note = "imagery unavailable, showing shaded relief"
            if texture is None:
                texture = relief_image(h, 2 * R / (G - 1))
            key = hashlib.md5(f"{lat:.6f},{lon:.6f},{R:.0f},{self.req['imagery']}".encode()).hexdigest()[:12]
            tex_path = os.path.join(self.cache, f"terrain_{key}.jpg")
            texture.save(tex_path, "JPG", 92)
            terrain = Terrain(lat, lon, R, h, pad, tex_path, attribution)
            terrain.note = note
            self.done.emit(terrain)
        except Exception as exc:   # bad data shouldn't take the window down
            self.failed.emit(f"Terrain failed: {exc}")


def relief_image(h, cell):
    """Hillshaded, elevation-tinted texture from a height grid."""
    dzdy, dzdx = np.gradient(h, cell, cell)
    nrm = np.stack([-dzdx, dzdy, np.ones_like(h)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    sun = np.array([-0.5, 0.5, 0.7])
    sun /= np.linalg.norm(sun)
    shade = np.clip(nrm @ sun, 0, 1) * 0.5 + 0.6
    span = max(float(np.ptp(h)), 1.0)
    f = ((h - h.min()) / span)[..., None]
    low, mid, high = np.array([150, 178, 120]), np.array([214, 196, 150]), np.array([246, 244, 238])
    col = np.where(f < 0.6, low + (mid - low) * (f / 0.6), mid + (high - mid) * ((f - 0.6) / 0.4))
    rgb = np.clip(col * shade[..., None], 0, 255).astype(np.uint8)
    rgb = np.ascontiguousarray(rgb)
    img = QtGui.QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.shape[1] * 3, QtGui.QImage.Format.Format_RGB888).copy()
    return img.scaled(1024, 1024, Qt.AspectRatioMode.IgnoreAspectRatio, Qt.TransformationMode.SmoothTransformation)


def parse_latlon(text):
    """'34.05, -118.24' / '34.05 -118.24' / '34.05N 118.24W' -> (lat, lon) or None."""
    s = text.strip().upper()
    m = re.findall(r"([-+]?\d+(?:\.\d+)?)\s*°?\s*([NSEW])?", s)
    if len(m) < 2:
        return None
    vals = []
    for num, hemi in m[:2]:
        v = float(num)
        if hemi in ("S", "W"):
            v = -abs(v)
        vals.append((v, hemi))
    (a, ha), (b, hb) = vals
    if ha in ("E", "W") or hb in ("N", "S"):
        a, b = b, a
    if not (-90 <= a <= 90 and -180 <= b <= 180):
        return None
    return a, b


def gps_from_dataset(ds):
    """Launch location from GPS columns in the log, if it has any."""
    cols = {c.lower(): c for c in ds.df.columns}
    lat = next((cols[c] for c in cols if re.fullmatch(r"(gps_)?lat(itude)?(_deg)?", c)), None)
    lon = next((cols[c] for c in cols if re.fullmatch(r"(gps_)?(lon|lng|long|longitude)(_deg)?", c)), None)
    if not lat or not lon:
        return None
    a, b = ds.array(lat), ds.array(lon)
    ok = np.flatnonzero(np.isfinite(a) & np.isfinite(b) & ((a != 0) | (b != 0)))
    return (float(a[ok[0]]), float(b[ok[0]])) if len(ok) else None


# ----------------------------------------------------------------------------------------------
# The widget (hosted in a ToolWindow by flight_viewer.py)
# ----------------------------------------------------------------------------------------------
_api_set = False


def _use_opengl():
    """Lines are only drawn wider than 1 px on OpenGL; must run before the first Quick window."""
    global _api_set
    if not _api_set:
        if not os.environ.get("QSG_RHI_BACKEND"):
            QQuickWindow.setGraphicsApi(QSGRendererInterface.GraphicsApi.OpenGL)
        _api_set = True


class Flight3DView(QtWidgets.QWidget):
    def __init__(self, main, parent=None):
        super().__init__(parent)
        _use_opengl()
        self.main = main
        self.settings = main.settings
        self.track: Track | None = None
        self.terrain: Terrain | None = None
        self.flight = None                # (launch, landing) of the current file
        self.t = 0.0
        self.range = (0.0, 1.0)
        self.playing = False
        self._last_tick = QtCore.QElapsedTimer()
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(15)
        self.timer.timeout.connect(self._tick)
        self.loader = TerrainLoader(self)
        self.loader.done.connect(self._terrain_ready)
        self.loader.failed.connect(self._terrain_failed)
        self.loader.progress.connect(lambda s: self._set_notice(s))

        self.quick = QQuickWidget(self)
        self.quick.setResizeMode(QQuickWidget.ResizeMode.SizeRootObjectToView)
        self.quick.setSource(QtCore.QUrl.fromLocalFile(os.path.join(HERE, "flight_3d.qml")))
        self.quick.setMinimumSize(400, 300)
        self.root = self.quick.rootObject()
        if self.root is None:
            errs = "\n".join(e.toString() for e in self.quick.errors())
            raise RuntimeError(f"3D scene failed to load:\n{errs}")
        self.geom = {name: self.root.findChild(QtCore.QObject, name) for name in
                     ("terrainGeom", "futureGeom", "pathGeom", "groundGeom", "dropGeom",
                      "bodyGeom", "noseGeom", "finGeom", "fin1Geom", "flameGeom")}

        self._build_ui()
        self._load_prefs()
        self._fill_datasets()
        self._rebuild_rocket()
        main_listen = getattr(parent, "listen", None)
        if main_listen:
            main_listen(main.files_changed, self._files_changed)
            main_listen(main.view_changed, self._view_changed)
            if hasattr(main, "cursor_moved"):
                main_listen(main.cursor_moved, self._graph_cursor)

    # ---- UI ------------------------------------------------------------------------------------
    def _build_ui(self):
        outer = QtWidgets.QHBoxLayout(self)
        outer.setContentsMargins(6, 6, 6, 6)
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.quick, 1)

        bar = QtWidgets.QHBoxLayout()
        self.play_btn = QtWidgets.QToolButton()
        self.play_btn.setText("▶")
        self.play_btn.setToolTip("Play / pause (Space)")
        self.play_btn.setFixedWidth(34)
        self.play_btn.clicked.connect(self.toggle_play)
        self.start_btn = QtWidgets.QToolButton()
        self.start_btn.setText("⏮")
        self.start_btn.setToolTip("Back to the start (Home)")
        self.start_btn.clicked.connect(lambda: self.set_time(self.range[0]))
        self.slider = QtWidgets.QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(0, 10000)
        self.slider.valueChanged.connect(self._slider_moved)
        self.time_lbl = QtWidgets.QLabel("—")
        self.time_lbl.setMinimumWidth(170)
        self.time_lbl.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        self.speed = QtWidgets.QComboBox()
        for s in SPEEDS:
            self.speed.addItem(f"{s:g}×", s)
        self.speed.setCurrentIndex(SPEEDS.index(1))
        self.speed.setToolTip("Playback speed")
        bar.addWidget(self.start_btn)
        bar.addWidget(self.play_btn)
        bar.addWidget(self.slider, 1)
        bar.addWidget(self.time_lbl)
        bar.addWidget(self.speed)
        left.addLayout(bar)
        outer.addLayout(left, 1)

        side = QtWidgets.QWidget()
        side.setFixedWidth(300)
        form = QtWidgets.QVBoxLayout(side)
        form.setContentsMargins(4, 0, 0, 0)

        g = QtWidgets.QGroupBox("Flight")
        gl = QtWidgets.QFormLayout(g)
        self.ds_combo = QtWidgets.QComboBox()
        self.ds_combo.currentIndexChanged.connect(self._dataset_changed)
        self.event_combo = QtWidgets.QComboBox()
        self.event_combo.activated.connect(self._jump_event)
        self.loop_cb = QtWidgets.QCheckBox("Loop playback")
        self.flightonly_cb = QtWidgets.QCheckBox("Play launch → landing only")
        self.flightonly_cb.setToolTip("Auto-crop the replay to the flight (from flight_state, else the "
                                      "accelerometers / altitude), on top of the main window's crop")
        self.flightonly_cb.toggled.connect(self._flightonly_changed)
        self.sync_cb = QtWidgets.QCheckBox("Sync with graph cursor")
        self.sync_cb.setToolTip("Hovering the graphs moves the rocket there (while paused), and the "
                                "graphs' cursor and readout follow the replay")
        gl.addRow("File", self.ds_combo)
        gl.addRow("Jump to", self.event_combo)
        gl.addRow(self.flightonly_cb)
        gl.addRow(self.loop_cb)
        gl.addRow(self.sync_cb)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Camera")
        gl = QtWidgets.QFormLayout(g)
        self.cam_combo = QtWidgets.QComboBox()
        self.cam_combo.addItems(CAMERAS)
        self.cam_combo.setToolTip("Chase: orbit the rocket · Overview: orbit the whole flight · "
                                  "Ground observer: tracking camera beside the pad · Onboard: looking aft")
        self.cam_combo.currentIndexChanged.connect(self._camera_changed)
        self.autozoom_cb = QtWidgets.QCheckBox("Auto-zoom (ground observer)")
        self.autozoom_cb.toggled.connect(lambda on: self.root.setProperty("autoZoom", on))
        reset = QtWidgets.QPushButton("Reset view")
        reset.clicked.connect(lambda: self.root.resetCamera())
        gl.addRow("View", self.cam_combo)
        gl.addRow(self.autozoom_cb)
        gl.addRow(reset)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Rocket && scene")
        gl = QtWidgets.QFormLayout(g)
        self.len_spin = QtWidgets.QDoubleSpinBox()
        self.len_spin.setRange(0.1, 20)
        self.len_spin.setDecimals(2)
        self.len_spin.setSingleStep(0.1)
        self.len_spin.setSuffix(" m")
        self.dia_spin = QtWidgets.QDoubleSpinBox()
        self.dia_spin.setRange(1, 100)
        self.dia_spin.setDecimals(1)
        self.dia_spin.setSuffix(" cm")
        self.scale_spin = QtWidgets.QDoubleSpinBox()
        self.scale_spin.setRange(1, 500)
        self.scale_spin.setDecimals(0)
        self.scale_spin.setSuffix(" ×")
        self.scale_spin.setToolTip("Draw the rocket bigger than life so it stays visible from far away")
        for w in (self.len_spin, self.dia_spin):
            w.valueChanged.connect(self._rebuild_rocket)
        self.scale_spin.valueChanged.connect(self._scale_changed)
        self.future_cb = QtWidgets.QCheckBox("Whole flight path")
        self.pathflight_cb = QtWidgets.QCheckBox("Path launch → landing only")
        self.pathflight_cb.setToolTip("Draw the path, ground track and drop line only between launch and "
                                      "landing (hides pad drift and post-landing EKF wander)")
        self.pathflight_cb.toggled.connect(self._path_span_changed)
        self.ground_cb = QtWidgets.QCheckBox("Ground track && drop line")
        self.grid_cb = QtWidgets.QCheckBox("Grid on the floor")
        self.future_cb.toggled.connect(lambda on: self.root.setProperty("showFuture", on))
        self.ground_cb.toggled.connect(lambda on: self.root.setProperty("showGroundTrack", on))
        self.grid_cb.toggled.connect(lambda on: self.root.setProperty("showGrid", on))
        gl.addRow("Length", self.len_spin)
        gl.addRow("Diameter", self.dia_spin)
        gl.addRow("Draw size", self.scale_spin)
        gl.addRow(self.future_cb)
        gl.addRow(self.pathflight_cb)
        gl.addRow(self.ground_cb)
        gl.addRow(self.grid_cb)
        legend = QtWidgets.QLabel(
            "<span style='color:#ff7330'>■</span> powered &nbsp;<span style='color:#338cff'>■</span> coast "
            "&nbsp;<span style='color:#a87aff'>■</span> descent<br><span style='color:#d23c3c'>■</span> "
            "red fin = board +x side")
        legend.setWordWrap(True)
        gl.addRow(legend)
        form.addWidget(g)

        g = QtWidgets.QGroupBox("Launch site terrain")
        gl = QtWidgets.QFormLayout(g)
        self.site_edit = QtWidgets.QLineEdit()
        self.site_edit.setPlaceholderText("lat, lon  e.g. 32.9401, -106.9196")
        self.site_edit.setToolTip("GPS launch location in decimal degrees (paste from a map app).\n"
                                  "Leave empty for the blank floor.")
        self.site_edit.returnPressed.connect(self.load_terrain)
        self.radius_spin = QtWidgets.QDoubleSpinBox()
        self.radius_spin.setRange(0, 30)
        self.radius_spin.setDecimals(1)
        self.radius_spin.setSingleStep(0.5)
        self.radius_spin.setSuffix(" km")
        self.radius_spin.setSpecialValueText("Auto")
        self.radius_spin.setToolTip("Half-width of the terrain patch around the pad (Auto: from the flight)")
        self.imagery_combo = QtWidgets.QComboBox()
        for key, (label, *_rest) in IMAGERY.items():
            self.imagery_combo.addItem(label, key)
        row = QtWidgets.QHBoxLayout()
        self.load_btn = QtWidgets.QPushButton("Load terrain")
        self.load_btn.clicked.connect(self.load_terrain)
        self.clear_btn = QtWidgets.QPushButton("Blank floor")
        self.clear_btn.clicked.connect(self.clear_terrain)
        row.addWidget(self.load_btn)
        row.addWidget(self.clear_btn)
        self.site_status = QtWidgets.QLabel("Blank floor.")
        self.site_status.setWordWrap(True)
        gl.addRow("Location", self.site_edit)
        gl.addRow("Area", self.radius_spin)
        gl.addRow("Surface", self.imagery_combo)
        gl.addRow(row)
        gl.addRow(self.site_status)
        form.addWidget(g)
        form.addStretch(1)
        outer.addWidget(side)

        for key, fn in (("Space", self.toggle_play), ("Home", lambda: self.set_time(self.range[0])),
                        ("End", lambda: self.set_time(self.range[1])),
                        ("Left", lambda: self.step(-0.1)), ("Right", lambda: self.step(0.1)),
                        ("Shift+Left", lambda: self.step(-1)), ("Shift+Right", lambda: self.step(1))):
            sc = QtGui.QShortcut(QtGui.QKeySequence(key), self)
            sc.setContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
            sc.activated.connect(fn)

    def _load_prefs(self):
        s = self.settings
        self.len_spin.setValue(float(s.value("3d/length", 1.5)))
        self.dia_spin.setValue(float(s.value("3d/diameter_cm", 10.0)))
        self.scale_spin.setValue(float(s.value("3d/scale", 1.0)))
        self.cam_combo.setCurrentIndex(int(s.value("3d/camera", 0)))
        self.autozoom_cb.setChecked(s.value("3d/autozoom", True, type=bool))
        self.future_cb.setChecked(s.value("3d/future", True, type=bool))
        self.ground_cb.setChecked(s.value("3d/ground", True, type=bool))
        self.grid_cb.setChecked(s.value("3d/grid", False, type=bool))
        self.loop_cb.setChecked(s.value("3d/loop", False, type=bool))
        self.flightonly_cb.setChecked(s.value("3d/flight_only", False, type=bool))
        self.pathflight_cb.setChecked(s.value("3d/path_flight_only", False, type=bool))
        self.sync_cb.setChecked(s.value("3d/sync", True, type=bool))
        self.site_edit.setText(str(s.value("3d/site", "")))
        self.radius_spin.setValue(float(s.value("3d/radius_km", 0.0)))
        i = self.imagery_combo.findData(s.value("3d/imagery", "satellite"))
        self.imagery_combo.setCurrentIndex(max(0, i))
        self.root.setProperty("showFuture", self.future_cb.isChecked())
        self.root.setProperty("showGroundTrack", self.ground_cb.isChecked())
        self.root.setProperty("showGrid", self.grid_cb.isChecked())
        self.root.setProperty("autoZoom", self.autozoom_cb.isChecked())

    def save_prefs(self):
        s = self.settings
        s.setValue("3d/length", self.len_spin.value())
        s.setValue("3d/diameter_cm", self.dia_spin.value())
        s.setValue("3d/scale", self.scale_spin.value())
        s.setValue("3d/camera", self.cam_combo.currentIndex())
        s.setValue("3d/autozoom", self.autozoom_cb.isChecked())
        s.setValue("3d/future", self.future_cb.isChecked())
        s.setValue("3d/ground", self.ground_cb.isChecked())
        s.setValue("3d/grid", self.grid_cb.isChecked())
        s.setValue("3d/loop", self.loop_cb.isChecked())
        s.setValue("3d/flight_only", self.flightonly_cb.isChecked())
        s.setValue("3d/path_flight_only", self.pathflight_cb.isChecked())
        s.setValue("3d/sync", self.sync_cb.isChecked())
        s.setValue("3d/site", self.site_edit.text())
        s.setValue("3d/radius_km", self.radius_spin.value())
        s.setValue("3d/imagery", self.imagery_combo.currentData())

    def shutdown(self):
        self.timer.stop()
        self.loader.cancel()
        self.save_prefs()

    # ---- datasets --------------------------------------------------------------------------
    def _fill_datasets(self):
        cur = self.ds_combo.currentData()
        self.ds_combo.blockSignals(True)
        self.ds_combo.clear()
        best = None
        for ds in self.main.datasets.values():
            cols = ds.df.columns
            usable = any(c in cols for c in ("alt_m", "baro_alt_m", "north_m")) or "qw" in cols
            if not usable:
                continue
            self.ds_combo.addItem(ds.label, ds.id)
            if best is None and "alt_m" in cols and "qw" in cols:
                best = ds.id
        i = self.ds_combo.findData(cur if cur is not None else best)
        self.ds_combo.setCurrentIndex(max(0, i))
        self.ds_combo.blockSignals(False)
        self._dataset_changed()

    def _files_changed(self):
        self._fill_datasets()

    def _dataset_changed(self, *_):
        ds = self.main.datasets.get(self.ds_combo.currentData())
        self.track = Track(ds) if ds is not None else None
        if self.track is None or self.track.empty:
            self.root.setProperty("notice", "No position or attitude data (needs north_m, east_m, alt_m "
                                  "and/or qw, qx, qy, qz)" if ds is not None else "Open a nav log first")
            for k in ("futureGeom", "pathGeom", "groundGeom", "dropGeom"):
                self.geom[k].set_mesh([])
            self.root.setProperty("hud", "")
            self.event_combo.clear()
            return
        self._set_notice("")
        self.flight = ds.flight_span() if hasattr(ds, "flight_span") else None
        if not self.site_edit.text().strip():
            gps = gps_from_dataset(ds)
            if gps:
                self.site_edit.setText(f"{gps[0]:.6f}, {gps[1]:.6f}")
        self._update_range()
        self._frame_scene()
        self._refill_events()
        launch = next((t for label, t in self.track.events() if label == "Launch"), None)
        start = max(self.range[0], launch - 2.0) if launch is not None else self.range[0]
        self.set_time(start)

    def _refill_events(self):
        self.event_combo.clear()
        self.event_combo.addItem("Start", self.range[0])
        for label, t in self.track.events():
            if self.range[0] <= t <= self.range[1]:
                self.event_combo.addItem(f"{label}  ({t:.2f} s)", t)
        self.event_combo.addItem("End", self.range[1])

    def _update_range(self):
        a, b = self.track.span()
        limits = [getattr(self.main, "crop", None)]
        if self.flightonly_cb.isChecked():
            limits.append(self.flight)
        for lim in limits:
            if lim and min(b, lim[1]) > max(a, lim[0]):
                a, b = max(a, lim[0]), min(b, lim[1])
        self.range = (a, b if b > a else a + 1e-3)

    def path_span(self):
        """Time span the path is drawn over: the playback range, narrowed to the flight if asked."""
        a, b = self.range
        if self.pathflight_cb.isChecked() and self.flight:
            a2, b2 = max(a, self.flight[0]), min(b, self.flight[1])
            if b2 > a2:
                return a2, b2
        return a, b

    def _flightonly_changed(self, *_):
        if self.track is None or self.track.empty:
            return
        self._update_range()
        self._refill_events()
        self._frame_scene()
        self.set_time(min(max(self.t, self.range[0]), self.range[1]))

    def _path_span_changed(self, *_):
        if self.track is None or self.track.empty:
            return
        self._rebuild_future()
        self._apply()

    def _view_changed(self):
        if self.track is None or self.track.empty:
            return
        old = self.range
        self._update_range()
        if self.range != old:
            self._refill_events()
            self._rebuild_future()
            self.set_time(min(max(self.t, self.range[0]), self.range[1]))

    def _frame_scene(self):
        """Camera targets, observer spot, fog and future path for the current track."""
        tr = self.track
        a, b = self.path_span()
        i0, i1 = np.searchsorted(tr.t, a), np.searchsorted(tr.t, b, "right")
        idx = np.arange(i0, max(i1, i0 + 1))
        lo, hi = tr.robust_extent(idx)
        lo, hi = np.minimum(lo, 0), np.maximum(hi, 0)
        size = float(np.max(hi - lo))
        center = (lo + hi) / 2
        self.root.setProperty("overviewTarget", QtGui.QVector3D(*map(float, center)))
        ov = max(30.0, size * 1.25 + 20)
        self.root.setProperty("defaultOverviewDist", ov)
        self.root.setProperty("overviewDist", ov)
        self.root.setProperty("fogFar", float(max(6000.0, ov * 6, size * 4)))
        apogee = float(hi[1])
        d = float(np.clip(0.45 * apogee, 60, 1500))
        self._observer_xz = np.array([-0.35 * d, d]) / math.hypot(0.35, 1)
        self._place_observer()
        self._scale_changed()
        self._rebuild_future()

    def _ground(self, x, z):
        if self.terrain is None:
            return np.zeros(np.shape(x))
        h = self.terrain.height_at(x, z)
        return np.where(np.isfinite(h), h, float(np.nanmin(self.terrain.h)))

    def _place_observer(self):
        x, z = self._observer_xz
        y = float(self._ground(np.array([x]), np.array([z]))[0]) + 1.7
        self.root.setProperty("observerPos", QtGui.QVector3D(float(x), y, float(z)))

    def _rebuild_future(self):
        tr = self.track
        if tr is None or tr.empty:
            return
        d = tr.dec
        a, b = self.path_span()
        sel = d[(tr.t[d] >= a) & (tr.t[d] <= b)]
        self.geom["futureGeom"].set_mesh(tr.p[sel], mode="strip")

    # ---- rocket ------------------------------------------------------------------------------
    def _rebuild_rocket(self, *_):
        L, D = self.len_spin.value(), self.dia_spin.value() / 100
        D = min(D, L / 3)
        for name, (p, n, i) in rocket_meshes(L, D).items():
            self.geom[name + "Geom"].set_mesh(p, normal=n, index=i)
        self.root.setProperty("rocketLength", L)
        self.root.setProperty("rocketRadius", D / 2)
        # onboard camera: just below the nose, between the +x and +z fins, looking aft
        c = math.sqrt(0.5)
        up, back = np.array([c, 0, c]), np.array([0, 1.0, 0])
        right = np.cross(up, back)
        self.root.setProperty("boardCamPos", QtGui.QVector3D(c * D * 0.9, L * 0.66, c * D * 0.9))
        q = mat_to_quat(np.column_stack([right, up, back]))
        self.root.setProperty("boardCamRot", QtGui.QQuaternion(*map(float, q)))
        self._scale_changed()

    def _scale_changed(self, *_):
        s = self.scale_spin.value()
        L = self.len_spin.value()
        self.root.setProperty("rocketScale", s)
        chase = max(3.0, 4.5 * L * s)
        self.root.setProperty("defaultChaseDist", chase)
        self.root.setProperty("chaseDist", chase)
        if self.track is not None and not self.track.empty:
            self._apply()

    def _camera_changed(self, i):
        self.root.setProperty("camMode", i)
        self.root.resetCamera()

    # ---- time ----------------------------------------------------------------------------------
    def toggle_play(self):
        if self.track is None or self.track.empty:
            return
        self.playing = not self.playing
        if self.playing:
            if self.t >= self.range[1] - 1e-6:
                self.t = self.range[0]
            self._last_tick.start()
            self.timer.start()
        else:
            self.timer.stop()
        self.play_btn.setText("⏸" if self.playing else "▶")

    def step(self, dt):
        self.set_time(self.t + dt)

    def _tick(self):
        dt = self._last_tick.restart() / 1000.0
        t = self.t + min(dt, 0.25) * self.speed.currentData()
        if t >= self.range[1]:
            if self.loop_cb.isChecked():
                t = self.range[0]
            else:
                t = self.range[1]
                self.toggle_play()
        self.set_time(t)

    def _slider_moved(self, v):
        a, b = self.range
        self.set_time(a + (b - a) * v / 10000, from_slider=True)

    def _jump_event(self, i):
        t = self.event_combo.itemData(i)
        if t is not None:
            self.set_time(float(t))

    def _graph_cursor(self, t):
        if self.sync_cb.isChecked() and not self.playing and self.track is not None and self.isVisible():
            self.set_time(t, from_graph=True)

    def set_time(self, t, from_slider=False, from_graph=False):
        if self.track is None or self.track.empty:
            return
        self.t = float(min(max(t, self.range[0]), self.range[1]))
        if not from_slider:
            a, b = self.range
            self.slider.blockSignals(True)
            self.slider.setValue(int(round((self.t - a) / (b - a) * 10000)) if b > a else 0)
            self.slider.blockSignals(False)
        self._apply()
        if self.sync_cb.isChecked() and not from_graph and hasattr(self.main, "set_time_marker"):
            self.main.set_time_marker(self.t)

    def _apply(self):
        tr = self.track
        p, q, row_i = tr.sample(self.t)
        s = self.scale_spin.value()
        L = self.len_spin.value()
        r = self.root
        r.setProperty("rocketPos", QtGui.QVector3D(*map(float, p)))
        r.setProperty("rocketRot", QtGui.QQuaternion(*map(float, q)))
        center = p + qrotate(q, [0, L * s / 2, 0])
        r.setProperty("rocketCenter", QtGui.QVector3D(*map(float, center)))
        state = int(tr.state[row_i]) if tr.state is not None else None
        r.setProperty("burning", state == 1)

        # flown path, its ground track and the drop line
        d = tr.dec
        a, b = self.path_span()
        k = int(np.searchsorted(tr.t[d], a, "left"))
        j = int(np.searchsorted(tr.t[d], min(self.t, b), "right"))
        pts, rgba = tr.p[d[k:j]], tr.dec_rgba[k:j]
        if a <= self.t <= b:   # end the flown path exactly at the rocket
            pts = np.vstack([pts, p[None, :]])
            rgba = np.vstack([rgba, [STATE_RGBA.get(state, (0.85, 0.85, 0.85, 1))]])
        self.geom["pathGeom"].set_mesh(pts, color=rgba, mode="strip")
        gy = self._ground(pts[:, 0], pts[:, 2]) + 0.15 if len(pts) else np.zeros(0)
        self.geom["groundGeom"].set_mesh(np.column_stack([pts[:, 0], gy, pts[:, 2]]) if len(pts) else [],
                                         mode="strip")
        below = float(self._ground(np.array([p[0]]), np.array([p[2]]))[0]) + 0.15
        if a <= self.t <= b:
            self.geom["dropGeom"].set_mesh(np.vstack([p, [p[0], below, p[2]]]), mode="lines")
        else:
            self.geom["dropGeom"].set_mesh([])

        self._update_hud(row_i, p, below)
        launch = next((t for label, t in tr.events() if label == "Launch"), None) if tr.state is not None else None
        rel = f"   T{self.t - launch:+.2f}" if launch is not None else ""
        self.time_lbl.setText(f"t = {self.t:8.2f} s{rel}")

    def _update_hud(self, i, p, ground_y):
        ds = self.track.ds
        row = int(self.track.rows[i])

        def val(col):
            if col in ds.df:
                v = ds.array(col)[row]
                return v if np.isfinite(v) else None
            return None

        lines = []
        st = self.track.state[i] if self.track.state is not None else None
        if st is not None:
            lines.append(f"<b>{STATE_NAMES.get(int(st), f'state {st}')}</b>")
        agl = p[1] - ground_y + 0.15 if self.terrain is not None else None
        alt = f"Alt     {p[1]:9.1f} m"
        if agl is not None and abs(agl - p[1]) > 0.5:
            alt += f"  ({agl:.0f} m AGL)"
        lines.append(alt)
        spd = val("speed_mps")
        vd = val("vd_mps")
        if spd is not None:
            lines.append(f"Speed   {spd:9.1f} m/s")
        if vd is not None:
            lines.append(f"Climb   {-vd:+9.1f} m/s")
        mach = val("mach")
        if mach is not None:
            lines.append(f"Mach    {mach:9.3f}")
        lines.append(f"Range   {math.hypot(p[0], p[2]):9.1f} m")
        tilt, roll = val("tilt_deg"), val("roll_deg")
        if tilt is not None:
            lines.append(f"Tilt    {tilt:9.1f}°")
        if roll is not None:
            lines.append(f"Roll    {roll:9.1f}°")
        self.root.setProperty("hud", "<br>".join(lines).replace("  ", "&nbsp;&nbsp;"))

    # ---- terrain -----------------------------------------------------------------------------
    def _set_notice(self, text):
        self.root.setProperty("notice", text)

    def load_terrain(self):
        site = parse_latlon(self.site_edit.text())
        if site is None:
            self.site_status.setText("<span style='color:#e34948'>Enter the launch location as "
                                     "\"lat, lon\" in decimal degrees.</span>")
            return
        radius = self.radius_spin.value() * 1000
        if radius <= 0:   # auto: cover the flight with some margin
            if self.track is not None and not self.track.empty:
                lo, hi = self.track.robust_extent()
                horiz = float(np.max(np.abs(np.r_[lo[[0, 2]], hi[[0, 2]]])))
                radius = float(np.clip(max(horiz * 1.6, hi[1] * 1.5, 1500), 1500, 15000))
            else:
                radius = 3000.0
        self.save_prefs()
        self.load_btn.setEnabled(False)
        self.site_status.setText(f"Loading {radius / 1000:.1f} km around {site[0]:.5f}, {site[1]:.5f}…")
        self.loader.load(site[0], site[1], radius, self.imagery_combo.currentData())

    def _terrain_ready(self, terrain: Terrain):
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.terrain = terrain
        pos, nrm, uv, idx = terrain.mesh()
        self.geom["terrainGeom"].set_mesh(pos, normal=nrm, uv=uv, index=idx)
        r = self.root
        r.setProperty("terrainTexture", QtCore.QUrl.fromLocalFile(terrain.texture))
        r.setProperty("floorY", float(np.nanmin(terrain.h)) - 1.0)
        r.setProperty("terrainOn", True)
        r.setProperty("attribution", terrain.attribution)
        r.setProperty("fogFar", float(max(r.property("fogFar"), terrain.R * 2.5)))
        extra = f" ({terrain.note})" if getattr(terrain, "note", "") else ""
        self.site_status.setText(
            f"Terrain {2 * terrain.R / 1000:.1f} km square, pad {terrain.pad_elev:.0f} m ASL, relief "
            f"{np.nanmin(terrain.h):+.0f} to {np.nanmax(terrain.h):+.0f} m{extra}.")
        self._place_observer()
        if self.track is not None and not self.track.empty:
            self._apply()

    def _terrain_failed(self, msg):
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.site_status.setText(f"<span style='color:#e34948'>{msg}</span> Keeping the current ground.")

    def clear_terrain(self):
        self.loader.cancel()
        self.load_btn.setEnabled(True)
        self._set_notice("")
        self.terrain = None
        r = self.root
        r.setProperty("terrainOn", False)
        r.setProperty("floorY", 0.0)
        r.setProperty("attribution", "")
        self.geom["terrainGeom"].set_mesh([])
        self.site_status.setText("Blank floor.")
        self._place_observer()
        if self.track is not None and not self.track.empty:
            self._apply()
