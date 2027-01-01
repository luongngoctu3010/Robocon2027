"""Uoc luong huong (yaw) + vi tri tam cua khoi hop tu depth, va tinh/ve khoi hop lap phuong 3D.

He toa do robot: x truoc, y trai, z len (doc theo trong luc, theo mount trong config.yaml).
Goc yaw = goc xoay quanh truc thang dung cua cac canh khoi so voi truc x robot, duong = nguoc chieu kim dong ho
(nhin tu tren xuong). Khoi hop co doi xung 90 do nen yaw chi xac dinh duoc trong khoang [-45, +45).
  yaw = 0   : mot mat khoi vuong goc huong nhin (truc x) cua robot
  yaw = +-45: khoi xoay cheo, nhin thay mot canh (goc nhon) huong ve phia truoc
"""
import math

import cv2
import numpy as np

# Thu tu 8 dinh: bit0 = +/- doc truc a, bit1 = +/- doc truc b, bit2 = +/- doc truc z (len)
EDGES_A = ((0, 1), (2, 3), (4, 5), (6, 7))
EDGES_B = ((0, 2), (1, 3), (4, 6), (5, 7))
EDGES_Z = ((0, 4), (1, 5), (2, 6), (3, 7))


def wrap90(deg: float) -> float:
    return (deg + 45.0) % 90.0 - 45.0


def axes_from_yaw(yaw_deg: float):
    r = math.radians(yaw_deg)
    return np.array([math.cos(r), math.sin(r)]), np.array([-math.sin(r), math.cos(r)])


def cam_points_to_robot(pts_cam: np.ndarray, R_mount: np.ndarray, t_mount: np.ndarray) -> np.ndarray:
    """(N,3) camera (x phai, y xuong, z truoc) -> robot (x truoc, y trai, z len)."""
    axes = np.stack([pts_cam[:, 2], -pts_cam[:, 0], -pts_cam[:, 1]], axis=1)
    return axes @ R_mount.T + t_mount


def robot_points_to_px(pts_r: np.ndarray, K, R_mount: np.ndarray, t_mount: np.ndarray):
    """(N,3) robot -> (N,2) pixel. Tra ve (pixel, tat_ca_diem_nam_truoc_camera)."""
    fx, fy, cx, cy = K
    axes = (pts_r - t_mount) @ R_mount            # = R^T (p - t) cho vector hang
    zc, xc, yc = axes[:, 0], -axes[:, 1], -axes[:, 2]
    ok = zc > 0.05
    zs = np.where(ok, zc, 1.0)
    return np.stack([fx * xc / zs + cx, fy * yc / zs + cy], axis=1), bool(ok.all())


def _rect_hug_costs(P: np.ndarray, yaws_deg: np.ndarray) -> np.ndarray:
    """Voi moi yaw: tong khoang cach tu cac diem den canh gan nhat cua hinh chu nhat bao. Cang nho = cang khop.
    Tinh dong thoi tat ca cac goc (vector hoa); np.partition thay cho np.percentile."""
    r = np.radians(yaws_deg).astype(np.float32)
    c, s = np.cos(r), np.sin(r)
    p = P @ np.stack([c, s])
    q = P @ np.stack([-s, c])
    n = len(P)
    k = int(n * 0.005)
    pp = np.partition(p, (k, n - 1 - k), axis=0)
    qq = np.partition(q, (k, n - 1 - k), axis=0)
    d = np.minimum(np.minimum(p - pp[k], pp[n - 1 - k] - p), np.minimum(q - qq[k], qq[n - 1 - k] - q))
    return np.maximum(d, 0.0).sum(axis=0)


def fit_yaw_rectangle(P: np.ndarray, max_points: int = 800) -> float:
    """Tim yaw (-45..45) sao cho cac diem nam sat bien hinh chu nhat nhat (quet 3 do roi tinh 0.25 do).

    Dung thay cho cv2.minAreaRect: khi chi nhin thay 2 mat ben (hinh chu L / chu V), minAreaRect bi
    nhap nhang (huong theo 2 canh hoac theo canh huyen deu cho dien tich nhu nhau) va hay sai 45 do.
    """
    if len(P) > max_points:
        P = P[np.linspace(0, len(P) - 1, max_points).astype(int)]
    P = (P - P.mean(axis=0)).astype(np.float32)
    grid = np.arange(-45.0, 45.0, 3.0)
    g0 = float(grid[int(np.argmin(_rect_hug_costs(P, grid)))])
    fine = np.arange(g0 - 3.0, g0 + 3.001, 0.25)
    return wrap90(float(fine[int(np.argmin(_rect_hug_costs(P, fine)))]))


def estimate_block_pose(color_bgr, depth_m, box, K, R_mount, t_mount, block_size,
                        sat_min=140, val_min=60, depth_shift=(0, 0), max_points=2500):
    """Tu cac diem be mat khoi (pixel mau do trong khung + depth) tinh yaw va tam khoi.

    block_size = (rong, sau, cao) tinh bang met. Tra ve dict hoac None neu khong du diem.
    """
    fx, fy, cx, cy = K
    H, W = depth_m.shape[:2]
    x1, y1, x2, y2 = (int(round(v)) for v in box)
    x1, y1, x2, y2 = max(x1, 0), max(y1, 0), min(x2, W), min(y2, H)
    if x2 - x1 < 8 or y2 - y1 < 8:
        return None

    hsv = cv2.cvtColor(color_bgr[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    h_, s_, v_ = cv2.split(hsv)
    mask = (((h_ <= 10) | (h_ >= 170)) & (s_ >= sat_min) & (v_ >= val_min)).astype(np.uint8)
    mask = cv2.erode(mask, np.ones((3, 3), np.uint8)) > 0
    if mask.sum() < 150:                           # it pixel do -> dung vung giua khung
        mask = np.zeros_like(mask)
        hh, ww = mask.shape
        mask[int(hh * 0.15):int(hh * 0.85), int(ww * 0.15):int(ww * 0.85)] = True
    ys, xs = np.nonzero(mask)
    if len(xs) > max_points:
        idx = np.random.default_rng(0).choice(len(xs), max_points, replace=False)
        ys, xs = ys[idx], xs[idx]

    u, v = xs + x1, ys + y1
    du = np.clip(u + int(depth_shift[0]), 0, W - 1)
    dv = np.clip(v + int(depth_shift[1]), 0, H - 1)
    z = depth_m[dv, du].astype(np.float64)
    ok = (z > 0.1) & (z < 5.0)
    if ok.sum() < 100:
        return None
    u, v, z = u[ok], v[ok], z[ok]

    dim_max = max(block_size[0], block_size[1])
    keep = np.abs(z - np.median(z)) < 0.7 * dim_max       # bo diem nen / diem bay (flying pixel)
    if keep.sum() < 100:
        return None
    u, v, z = u[keep], v[keep], z[keep]

    pts = cam_points_to_robot(np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1), R_mount, t_mount)
    P = pts[:, :2]
    near = np.linalg.norm(P - np.median(P, axis=0), axis=1) < 0.8 * math.hypot(block_size[0], block_size[1])
    if near.sum() < 100:
        return None
    pts, P = pts[near], P[near]
    # diem be mat (he camera) lay tu dung tap diem da loc -> khoang cach khong bi dinh nen
    uu, vv, zz = u[near], v[near], z[near]
    zm = float(np.median(zz))
    surface_cam = ((float(np.median(uu)) - cx) * zm / fx, (float(np.median(vv)) - cy) * zm / fy, zm)

    # --- yaw: khop hinh chu nhat vao cac diem be mat khi chieu len mat phang nam ngang ---
    yaw = fit_yaw_rectangle(P)
    a, b = axes_from_yaw(yaw)
    pa = np.percentile(P @ a, [1, 99])
    pb = np.percentile(P @ b, [1, 99])
    ea, eb = float(pa[1] - pa[0]), float(pb[1] - pb[0])       # kich thuoc phan nhin thay duoc theo 2 truc
    mid_a, mid_b = float(pa.mean()), float(pb.mean())

    w, d, h = block_size
    # gan (rong, sau) cho truc a/b sao cho phan nhin thay khong vuot qua kich thuoc that
    best = min(((w, d), (d, w)), key=lambda wd: max(0.0, ea - wd[0]) + max(0.0, eb - wd[1]))
    Wa, Wb = best
    if max(ea, eb) > 1.8 * max(w, d):                         # du lieu nhieu / lan nen
        return None

    # --- tam: tam phan nhin thay + day lui ra xa camera phan chua nhin thay (mat khuat) ---
    center_xy = a * mid_a + b * mid_b
    to_ctr = center_xy - t_mount[:2]
    sa = 1.0 if float(a @ to_ctr) >= 0 else -1.0
    sb = 1.0 if float(b @ to_ctr) >= 0 else -1.0
    center_xy = center_xy + sa * a * max(0.0, Wa - ea) / 2.0 + sb * b * max(0.0, Wb - eb) / 2.0
    z_top = float(np.percentile(pts[:, 2], 98))               # mep tren cua khoi
    center = (float(center_xy[0]), float(center_xy[1]), z_top - h / 2.0)
    return {"yaw": yaw, "center": center, "dims": (Wa, Wb, h), "n": int(len(P)), "extent": (ea, eb),
            "surface_cam": surface_cam}


def cuboid_corners_robot(center, yaw_deg, dims) -> np.ndarray:
    a, b = axes_from_yaw(yaw_deg)
    a3, b3, z3 = np.array([a[0], a[1], 0.0]), np.array([b[0], b[1], 0.0]), np.array([0.0, 0.0, 1.0])
    Wa, Wb, Hh = dims
    c = np.asarray(center, dtype=float)
    out = []
    for i in range(8):
        sa = 1.0 if i & 1 else -1.0
        sb = 1.0 if i & 2 else -1.0
        sz = 1.0 if i & 4 else -1.0
        out.append(c + sa * a3 * Wa / 2 + sb * b3 * Wb / 2 + sz * z3 * Hh / 2)
    return np.array(out)


def front_face(center, yaw_deg, cam_xy):
    """Mat ben huong ve phia camera nhat. Tra ve (4 chi so dinh theo thu tu vong, phap tuyen ngoai 2D)."""
    a, b = axes_from_yaw(yaw_deg)
    to_cam = np.asarray(cam_xy, dtype=float) - np.asarray(center[:2], dtype=float)
    cands = []
    for sgn in (1, -1):
        base_a = 1 if sgn > 0 else 0
        cands.append(([base_a, base_a + 2, base_a + 6, base_a + 4], sgn * a))
        base_b = 2 if sgn > 0 else 0
        cands.append(([base_b, base_b + 1, base_b + 5, base_b + 4], sgn * b))
    idx, normal = max(cands, key=lambda c: float(c[1] @ to_cam))
    return tuple(idx), normal


def visible_edges(center, yaw_deg, dims, cam_pos):
    """12 gia tri True/False theo thu tu EDGES_A + EDGES_B + EDGES_Z: canh co nhin thay tu camera
    (canh nam tren it nhat mot mat quay ve phia camera). Canh khuat duoc ve mo de de nhin."""
    a, b = axes_from_yaw(yaw_deg)
    to_cam = np.asarray(cam_pos, dtype=float) - np.asarray(center, dtype=float)
    na, nb = np.array([a[0], a[1], 0.0]), np.array([b[0], b[1], 0.0])
    vis = {(0, 1): float(na @ to_cam) > 0, (0, 0): float(-na @ to_cam) > 0,
           (1, 1): float(nb @ to_cam) > 0, (1, 0): float(-nb @ to_cam) > 0,
           (2, 1): to_cam[2] > dims[2] / 2, (2, 0): to_cam[2] < -dims[2] / 2}
    out = []
    for i, j in EDGES_A + EDGES_B + EDGES_Z:
        k = (i ^ j).bit_length() - 1                         # bit khac nhau giua 2 dinh = huong cua canh
        out.append(any(vis[(m, (i >> m) & 1)] for m in range(3) if m != k))
    return tuple(out)
