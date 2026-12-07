"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR, không dùng camera. Xem docs/STRETCH.md.

Ý tưởng:
  - Tường cố định trong {W}. Trong mỗi vòng quét, fit một đường thẳng qua các điểm tường (label 0) trong {L}.
    Góc φ_L của đường đó đổi ngược chiều với yaw robot: ψ(t) = const − φ_L(t). Hằng số const gồm cả góc
    lệch lắp đặt θ, nhưng biến mất khi lấy đạo hàm, nên phép đo yaw-rate không phụ thuộc calib.
  - Robot quay trong lúc quét làm tường cong, nên trước khi fit ta deskew từng vòng quét bằng yaw-rate ước lượng
    từ chính LiDAR (lặp vài lần, không dùng odom). Khi đó góc ứng với đầu vòng quét thật: t_k = scan_stamp − τ.
  - Yaw-rate LiDAR ω_L tính bằng sai phân giữa hai vòng quét liên tiếp, gán ở thời điểm giữa hai vòng.
  - Yaw-rate odom được lọc bằng cùng sai phân đó: ω_O(t, Δ) = (ψ(t + Δ/2) − ψ(t − Δ/2)) / Δ, để hai chuỗi có
    cùng đáp ứng tần số.
  - Với mỗi τ trên lưới, tính hệ số tương quan chuẩn hoá giữa ω_L và ω_O lấy tại các thời điểm đã dời τ, rồi
    chọn τ cho tương quan lớn nhất. Sau đó quét mịn quanh đỉnh.

Chạy:  python stretch/xcorr_offset.py [thư_mục_log ...]
Mặc định chạy trên data/my_log và so với results/cp5_time.json; nếu truyền thêm tests/fixtures/P1 P2 thì so với
đáp án công khai trong tests/fixtures/params_public.json (chỉ để kiểm chứng, không dùng để tính).
Ghi results/stretch_ST2.json và results/fig_stretch_ST2.png.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAB))

from lib.io import load_log  # noqa: E402

RES = LAB / "results"


def _pca_angle(xy: np.ndarray) -> float:
    xy = xy - xy.mean(axis=0)
    _, _, vt = np.linalg.svd(xy, full_matrices=False)  # hướng chính của đám điểm là hướng tường
    return float(np.arctan2(vt[0, 1], vt[0, 0]))


def wall_angles(lidar: dict, min_points: int = 20, iters: int = 3) -> tuple[np.ndarray, np.ndarray]:
    """Góc đường tường (rad) trong {L} tại thời điểm ĐẦU mỗi vòng quét, đã unwrap theo chu kỳ π.

    Khi robot quay, tường trong một vòng quét bị cong (điểm đo sau đã quay thêm ω·t_rel), nên góc PCA của
    điểm thô không ứng với một thời điểm rõ ràng. Ta tự deskew bằng yaw-rate của chính LiDAR (không dùng odom):
    xoay điểm i một góc ω·t_rel[i] để đưa về {L} lúc đầu vòng quét, ước lượng ω từ góc của các vòng kề nhau, lặp
    vài lần. Trả (scan_ids, phi).
    """
    P, lab, sid = lidar["points"], lidar["label"], lidar["scan_id"]
    ids, pts = [], []
    for s in range(len(lidar["scan_stamp"])):
        m = (sid == s) & (lab == 0)
        if m.sum() >= min_points:
            ids.append(s)
            pts.append(P[m])
    ids = np.asarray(ids)
    stamp = lidar["scan_stamp"][ids]
    omega = np.zeros(ids.size)  # yaw-rate robot ước lượng từ LiDAR, rad/s
    for _ in range(iters):
        phi = []
        for k, Q in enumerate(pts):
            # robot quay +ω·t_rel sau đầu vòng ⇒ điểm trong {L} bị quay −ω·t_rel; xoay ngược lại +ω·t_rel
            a = omega[k] * Q[:, 3]
            c, sn = np.cos(a), np.sin(a)
            xy = np.column_stack([c * Q[:, 0] - sn * Q[:, 1], sn * Q[:, 0] + c * Q[:, 1]])
            phi.append(_pca_angle(xy))
        phi = np.unwrap(2 * np.asarray(phi)) / 2  # đường thẳng không có chiều: góc chỉ xác định mod π
        omega = -np.gradient(phi, stamp)  # robot quay +ψ thì tường quay −ψ trong {L}
    return ids, phi


def lidar_yaw_rate(log) -> dict:
    """Yaw-rate suy ra từ góc tường giữa hai vòng quét liên tiếp (theo timestamp driver, chưa trừ τ)."""
    ids, phi = wall_angles(log.lidar)
    t_raw = log.lidar["scan_stamp"][ids]  # góc ứng với đầu vòng quét = scan_stamp − τ
    consecutive = np.diff(ids) == 1
    dt = np.diff(t_raw)
    w = -np.diff(phi) / dt
    return {"t_mid_raw": (0.5 * (t_raw[1:] + t_raw[:-1]))[consecutive],
            "dt": dt[consecutive], "w": w[consecutive]}


def odom_rate(odom: dict, t, dt) -> np.ndarray:
    """Yaw-rate odom lọc bằng cùng sai phân với LiDAR."""
    psi = np.unwrap(odom["yaw"])
    a = np.interp(t - dt / 2, odom["t"], psi)
    b = np.interp(t + dt / 2, odom["t"], psi)
    return (b - a) / dt


def xcorr_tau(log, grid_ms=None) -> tuple[float, dict]:
    """τ (s) làm ω_L(t − τ) khớp ω_O nhất theo hệ số tương quan chuẩn hoá."""
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 1.0)
    L = lidar_yaw_rate(log)
    t0, t1 = log.odom["t"][0] + 0.3, log.odom["t"][-1] - 0.3  # chừa lề cho mọi τ trên lưới

    def score(tau_ms):
        t = L["t_mid_raw"] - tau_ms / 1000.0
        m = (t - L["dt"] / 2 >= t0) & (t + L["dt"] / 2 <= t1)
        wo = odom_rate(log.odom, t[m], L["dt"][m])
        return float(np.corrcoef(L["w"][m], wo)[0, 1])

    corr = np.array([score(g) for g in grid_ms])
    best = float(grid_ms[int(np.argmax(corr))])
    fine = best + np.arange(-2.0, 2.0 + 1e-9, 0.05)
    best = float(fine[int(np.argmax([score(g) for g in fine]))])
    return best / 1000.0, {"grid_ms": list(map(float, grid_ms)), "corr": corr.tolist(), "n_pairs": int(L["w"].size)}


def straight_only_check(log, tau: float) -> dict:
    """Thử cùng phương pháp nhưng chỉ dùng S0–S2 (không quay): đường tương quan không có đỉnh rõ."""
    L = lidar_yaw_rate(log)
    t_end = log.segment("S2")[1]
    m = L["t_mid_raw"] < t_end
    grid = np.arange(-50.0, 250.0 + 1e-9, 5.0)
    corr = []
    for g in grid:
        t = L["t_mid_raw"][m] - g / 1000.0
        ok = (t - 0.06 >= log.odom["t"][0]) & (t + 0.06 <= log.odom["t"][-1])
        wo = odom_rate(log.odom, t[ok], L["dt"][m][ok])
        corr.append(float(np.corrcoef(L["w"][m][ok], wo)[0, 1]))
    corr = np.array(corr)
    return {"grid_ms": grid.tolist(), "corr": corr.tolist(),
            "corr_max": float(corr.max()), "corr_min": float(corr.min()),
            "argmax_ms": float(grid[int(np.argmax(corr))]),
            "std_w_lidar_deg_s": float(np.degrees(np.std(L["w"][m]))),
            "std_w_odom_deg_s": float(np.degrees(np.std(odom_rate(log.odom, L["t_mid_raw"][m] - tau, L["dt"][m]))))}


def main(argv) -> int:
    logs = argv or ["data/my_log"]
    params = json.loads((LAB / "tests/fixtures/params_public.json").read_text(encoding="utf-8"))
    out = {"method": "cross-correlation yaw-rate odom vs góc tường LiDAR (PCA mỗi vòng quét), không dùng camera",
           "logs": {}}
    curves = {}
    for path in logs:
        log = load_log(LAB / path)
        tau, cur = xcorr_tau(log)
        name = Path(path).name
        rec = {"tau_xcorr_ms": tau * 1000.0, "corr_peak": max(cur["corr"]), "n_rate_pairs": cur["n_pairs"],
               "straight_only": straight_only_check(log, tau)}
        if name == "my_log":
            cp5 = json.loads((RES / "cp5_time.json").read_text(encoding="utf-8"))
            rec["tau_estimate_tau_ms"] = cp5["tau_ms"]
            rec["tau_estimate_tau_initial_calib_ms"] = cp5["tau_initial_calib_ms"]
            rec["diff_vs_estimate_tau_ms"] = rec["tau_xcorr_ms"] - cp5["tau_ms"]
        elif name in params:
            rec["tau_true_ms"] = params[name]["tau_s"] * 1000.0
            rec["diff_vs_true_ms"] = rec["tau_xcorr_ms"] - rec["tau_true_ms"]
        out["logs"][name] = rec
        curves[name] = cur
        print(f"{name}: tau_xcorr = {rec['tau_xcorr_ms']:.2f} ms, corr đỉnh = {rec['corr_peak']:.4f}",
              {k: round(v, 2) for k, v in rec.items() if k.startswith(("diff", "tau_est", "tau_true"))})
    (RES / "stretch_ST2.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for name, cur in curves.items():
        ax[0].plot(cur["grid_ms"], cur["corr"], label=f"{name}: τ = {out['logs'][name]['tau_xcorr_ms']:.1f} ms")
        so = out["logs"][name]["straight_only"]
        ax[1].plot(so["grid_ms"], so["corr"], label=name)
    ax[0].set(xlabel="τ (ms)", ylabel="tương quan ω_LiDAR ↔ ω_odom", title="Cả log (có đoạn quay S3)")
    ax[1].set(xlabel="τ (ms)", ylabel="tương quan", title="Chỉ S0–S2 (không quay)")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RES / "fig_stretch_ST2.png", dpi=120)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
