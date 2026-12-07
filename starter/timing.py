"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    t_query = np.asarray(t_query, float)
    t = np.asarray(odom["t"], float)
    if np.any(t_query < t[0]) or np.any(t_query > t[-1]):
        raise ExtrapolationError("t_query nằm ngoài khoảng dữ liệu odom")
    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    return (np.interp(t_query, t, odom["x"]), np.interp(t_query, t, odom["y"]),
            np.interp(t_query, t, yaw))


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    # {L} → {B} lúc t_point
    p_B = frames.transform(calib["T_B_L"], c_L)
    # {B}(t_point) → {W}
    x1, y1, yaw1 = interp_pose(np.atleast_1d(t_point), odom)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw1), p_B) + np.column_stack([x1, y1, np.zeros_like(x1)])
    # {W} → {B}(t_cam): R(yaw)ᵀ·(p_W − t)
    x2, y2, yaw2 = interp_pose(np.atleast_1d(t_cam), odom)
    d = p_W - np.column_stack([x2, y2, np.zeros_like(x2)])
    p_B2 = np.einsum("nji,nj->ni", lib_rot_z_batch(yaw2), d)
    # {B} → {C} → pixel
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B2)
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, float)

    def cost(tau_s):
        """(sse tổng, rms tổng, rms từng đoạn) tại một giá trị tau."""
        sse, n_tot, per_seg = 0.0, 0, {}
        for seg in segments:
            rms, n = tau_cost(log, calib, tau_s, seg)
            per_seg[seg] = rms
            if n and np.isfinite(rms):
                sse += rms ** 2 * n
                n_tot += n
        return sse, (float(np.sqrt(sse / n_tot)) if n_tot else float("nan")), per_seg

    curves = {"grid_ms": grid_ms.tolist(), **{seg: [] for seg in segments}, "total": []}
    sses = []
    for g in grid_ms:
        sse, total, per_seg = cost(g / 1000.0)
        sses.append(sse)
        curves["total"].append(total)
        for seg in segments:
            curves[seg].append(per_seg[seg])
    best = float(grid_ms[int(np.argmin(sses))])
    fine = best + np.arange(-3.0, 3.0 + 1e-9, 0.25)
    best = float(fine[int(np.argmin([cost(g / 1000.0)[0] for g in fine]))])
    return best / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_pt = log.lidar["scan_stamp"][cen["scan_id"]] - tau + cen["t_rel"]
    odom = log.odom
    inside = (t_pt >= odom["t"][0]) & (t_pt <= odom["t"][-1])
    means = {}
    for seg in ("S0", "S1", "S2"):
        a, b = log.segment(seg)
        m = inside & (t_pt >= a) & (t_pt <= b)
        x, y, yaw = interp_pose(t_pt[m], odom)
        p_B = frames.transform(calib["T_B_L"], cen["c_L"][m])
        p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B) + np.column_stack([x, y, np.zeros_like(x)])
        ids = cen["pole_id"][m]
        means[seg] = {int(k): p_W[ids == k, 0].mean() for k in np.unique(ids)}

    def dx(seg):
        common = sorted(set(means[seg]) & set(means["S0"]))
        return float(np.mean([means[seg][k] - means["S0"][k] for k in common]))

    def speed(seg):
        a, b = log.segment(seg)
        m = (odom["t"] >= a) & (odom["t"] <= b)
        xs, ys, ts = odom["x"][m], odom["y"][m], odom["t"][m]
        return float(np.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) / (ts[-1] - ts[0]))

    d1, d2, v1, v2 = dx("S1"), dx("S2"), speed("S1"), speed("S2")
    return {"dx_S1_m": d1, "dx_S2_m": d2, "v_S1": v1, "v_S2": v2, "ratio": d1 / d2,
            "tau_S1_ms": (tau + d1 / v1) * 1000.0, "tau_S2_ms": (tau + d2 / v2) * 1000.0}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_L = np.atleast_2d(np.asarray(points_L, float))
    t_rel = np.asarray(t_rel, float)
    p_B = frames.transform(calib["T_B_L"], points_L)
    # {B} lúc đo từng điểm → {W}
    x, y, yaw = interp_pose(t0 + t_rel, odom)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B) + np.column_stack([x, y, np.zeros_like(x)])
    # {W} → {B} lúc t0
    x0, y0, yaw0 = interp_pose(np.array([t0]), odom)
    R0 = frames.rot_z(float(yaw0[0]))
    return (p_W - np.array([x0[0], y0[0], 0.0])) @ R0


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]  # B4: t_recv trễ hơn t_meas 30 ms, dùng t_recv làm τ ước lượng lệch 30 ms


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
