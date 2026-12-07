"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md.

Mô phỏng (chỉ numpy, không dùng OpenCV):
  - Camera thật: ảnh 1280×720, fx = fy = 800, (cx, cy) = (640, 360), méo xuyên tâm k1 = −0,25, k2 = 0,08.
  - Bàn cờ 9×6 góc trong, ô 4 cm. Mỗi lần hiệu chuẩn chụp 12 ảnh, nhiễu phát hiện góc σ = 0,3 px.
  - Cách A "giữa ảnh": tâm bàn cờ chỉ nằm trong vùng giữa ảnh, bàn gần như song song mặt ảnh (nghiêng ≤ 5°).
  - Cách B "phủ đều": tâm bàn cờ rải khắp ảnh kể cả các góc, nghiêng tới 35°.
  - Hiệu chuẩn bằng Levenberg–Marquardt trên toàn bộ tham số (fx, fy, cx, cy, k1, k2 và pose 6 bậc của từng ảnh),
    giống bước tối ưu cuối của phương pháp Zhang. Khởi tạo: f lệch 15 %, tâm ảnh ở giữa, k = 0, pose thật cộng
    nhiễu (để mô phỏng bước khởi tạo tuyến tính).
  - Lặp 30 lần cho mỗi cách. Ngoài RMS trên ảnh dùng để hiệu chuẩn, đo thêm RMS trên một bộ ảnh kiểm tra phủ
    đều ảnh (không dùng để hiệu chuẩn) và sai số tái chiếu ở góc ảnh.

Chạy: python stretch/calib_coverage.py. Ghi results/stretch_ST3.json và results/fig_stretch_ST3.png.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

LAB = Path(__file__).resolve().parents[1]
RES = LAB / "results"

W, H = 1280, 720
TRUE = np.array([800.0, 800.0, 640.0, 360.0, -0.25, 0.08])  # fx, fy, cx, cy, k1, k2
GRID = np.array([[i * 0.04, j * 0.04, 0.0] for j in range(6) for i in range(9)])
GRID -= GRID.mean(axis=0)
SIGMA = 0.3


def rodrigues(r):
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * Kx + (1 - np.cos(th)) * Kx @ Kx


def project(intr, rvec, t, P):
    fx, fy, cx, cy, k1, k2 = intr
    Pc = P @ rodrigues(rvec).T + t
    x, y = Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2]
    r2 = x * x + y * y
    s = 1 + k1 * r2 + k2 * r2 * r2
    return np.column_stack([fx * s * x + cx, fy * s * y + cy])


def make_view(rng, mode):
    """Sinh pose bàn cờ sao cho mọi góc nằm trong ảnh."""
    for _ in range(1000):
        if mode == "center":
            u, v = rng.uniform(W * 0.4, W * 0.6), rng.uniform(H * 0.4, H * 0.6)
            tilt = np.radians(5)
        else:
            u, v = rng.uniform(W * 0.12, W * 0.88), rng.uniform(H * 0.15, H * 0.85)
            tilt = np.radians(35)
        Z = rng.uniform(0.6, 1.2)
        x, y = (u - TRUE[2]) / TRUE[0], (v - TRUE[3]) / TRUE[1]
        t = np.array([x * Z, y * Z, Z])
        rvec = np.array([rng.uniform(-tilt, tilt), rng.uniform(-tilt, tilt), rng.uniform(-0.3, 0.3)])
        uv = project(TRUE, rvec, t, GRID)
        if np.all((uv[:, 0] > 5) & (uv[:, 0] < W - 5) & (uv[:, 1] > 5) & (uv[:, 1] < H - 5)):
            return rvec, t, uv
    raise RuntimeError("không sinh được pose")


def residuals(theta, obs):
    intr = theta[:6]
    out = []
    for k, uv in enumerate(obs):
        p = theta[6 + 6 * k: 12 + 6 * k]
        out.append((project(intr, p[:3], p[3:], GRID) - uv).ravel())
    return np.concatenate(out)


def calibrate(obs, theta0, iters=60):
    """Levenberg–Marquardt với Jacobian số (sai phân tiến)."""
    th = theta0.copy()
    lam = 1e-3
    r = residuals(th, obs)
    for _ in range(iters):
        J = np.empty((r.size, th.size))
        for j in range(th.size):
            h = 1e-6 * max(1.0, abs(th[j]))
            tj = th.copy()
            tj[j] += h
            J[:, j] = (residuals(tj, obs) - r) / h
        A, g = J.T @ J, J.T @ r
        while True:
            step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
            r_new = residuals(th + step, obs)
            if r_new @ r_new < r @ r:
                th, r, lam = th + step, r_new, lam * 0.3
                break
            lam *= 10
            if lam > 1e10:
                return th, J
        if np.linalg.norm(step) < 1e-10 * (1 + np.linalg.norm(th)):
            break
    return th, J


def corner_error(intr):
    """Sai số (px) khi dùng intrinsics ước lượng để chiếu một điểm ở góc ảnh và ở tâm ảnh."""
    out = {}
    for name, (u, v) in {"corner": (40, 40), "center": (W / 2 + 20, H / 2 + 20)}.items():
        # tia thật qua pixel (u, v): khử méo bằng lặp điểm bất động trên camera thật
        x0, y0 = (u - TRUE[2]) / TRUE[0], (v - TRUE[3]) / TRUE[1]
        x, y = x0, y0
        for _ in range(50):
            r2 = x * x + y * y
            s = 1 + TRUE[4] * r2 + TRUE[5] * r2 * r2
            x, y = x0 / s, y0 / s
        uv = project(intr, np.zeros(3), np.zeros(3), np.array([[x * 5, y * 5, 5.0]]))[0]
        out[name] = float(np.hypot(uv[0] - u, uv[1] - v))
    return out


def run_trial(rng, mode, test_views):
    views = [make_view(rng, mode) for _ in range(12)]
    obs = [uv + rng.normal(0, SIGMA, uv.shape) for _, _, uv in views]
    theta0 = [TRUE[0] * 1.15, TRUE[1] * 1.15, W / 2, H / 2, 0.0, 0.0]
    for rvec, t, _ in views:
        theta0 += list(rvec + rng.normal(0, 0.05, 3)) + list(t * rng.uniform(0.9, 1.1))
    th, J = calibrate(obs, np.array(theta0))
    r = residuals(th, obs)
    intr = th[:6]
    # σ ước lượng của f từ ma trận hiệp phương sai (JᵀJ)⁻¹·s²: độ bất định "bộ giải tự báo"
    s2 = r @ r / (r.size - th.size)
    cov = np.linalg.pinv(J.T @ J) * s2
    # RMS trên bộ ảnh kiểm tra phủ đều: chỉ hiệu chỉnh lại pose (intrinsics giữ nguyên)
    test_sq = []
    for rvec, t, uv in test_views:
        uv_obs = uv + rng.normal(0, SIGMA, uv.shape)
        th_t = np.concatenate([intr, rvec, t])
        for _ in range(20):  # Gauss–Newton chỉ trên 6 tham số pose
            res = (project(intr, th_t[6:9], th_t[9:], GRID) - uv_obs).ravel()
            Jt = np.empty((res.size, 6))
            for j in range(6):
                tj = th_t.copy()
                tj[6 + j] += 1e-6
                Jt[:, j] = ((project(intr, tj[6:9], tj[9:], GRID) - uv_obs).ravel() - res) / 1e-6
            th_t[6:] -= np.linalg.lstsq(Jt, res, rcond=None)[0]
        res = (project(intr, th_t[6:9], th_t[9:], GRID) - uv_obs).ravel()
        test_sq.append(res @ res / (res.size / 2))
    ce = corner_error(intr)
    return {"rms_calib_px": float(np.sqrt(r @ r / (r.size / 2))),
            "rms_test_full_coverage_px": float(np.sqrt(np.mean(test_sq))),
            "fx_err_pct": float(100 * (intr[0] - TRUE[0]) / TRUE[0]),
            "fy_err_pct": float(100 * (intr[1] - TRUE[1]) / TRUE[1]),
            "cx_err_px": float(intr[2] - TRUE[2]), "cy_err_px": float(intr[3] - TRUE[3]),
            "k1": float(intr[4]), "k2": float(intr[5]),
            "fx_sigma_reported_pct": float(100 * np.sqrt(cov[0, 0]) / TRUE[0]),
            "err_corner_px": ce["corner"], "err_center_px": ce["center"]}


def summarize(trials):
    keys = trials[0].keys()
    out = {}
    for k in keys:
        a = np.array([t[k] for t in trials])
        out[k] = {"median": float(np.median(a)), "p95_abs": float(np.percentile(np.abs(a), 95)),
                  "mean": float(np.mean(a)), "std": float(np.std(a))}
    return out


def main() -> int:
    rng = np.random.default_rng(21)
    n = 30
    test_views = [make_view(rng, "full") for _ in range(8)]
    res = {"setup": {"image": [W, H], "true_intrinsics": dict(zip(["fx", "fy", "cx", "cy", "k1", "k2"], TRUE.tolist())),
                     "board": "9x6 góc, ô 4 cm", "views_per_calib": 12, "noise_px": SIGMA, "trials": n,
                     "center": "tâm bàn cờ trong 20 % giữa ảnh, nghiêng ≤ 5°",
                     "full": "tâm bàn cờ rải 12–88 % ảnh, nghiêng ≤ 35°"}}
    raw = {}
    for mode in ("center", "full"):
        raw[mode] = [run_trial(rng, mode, test_views) for _ in range(n)]
        res[mode] = summarize(raw[mode])
        s = res[mode]
        print(f"{mode:6s}: RMS calib {s['rms_calib_px']['median']:.3f} px | RMS test phủ đều "
              f"{s['rms_test_full_coverage_px']['median']:.3f} px | |Δfx| p95 {s['fx_err_pct']['p95_abs']:.2f} % "
              f"(σ bộ giải báo {s['fx_sigma_reported_pct']['median']:.2f} %) | lỗi ở góc ảnh "
              f"{s['err_corner_px']['median']:.2f} px")
    (RES / "stretch_ST3.json").write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding="utf-8")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(13, 4))
    for mode, c in (("center", "tab:red"), ("full", "tab:blue")):
        tr = raw[mode]
        ax[0].scatter([t["rms_calib_px"] for t in tr], [abs(t["fx_err_pct"]) for t in tr], c=c, s=14, label=mode)
        ax[1].scatter([t["rms_test_full_coverage_px"] for t in tr], [abs(t["fx_err_pct"]) for t in tr], c=c, s=14,
                      label=mode)
    r_demo = np.random.default_rng(3)
    for mode, c in (("center", "tab:red"), ("full", "tab:blue")):
        for _ in range(12):
            uv = make_view(r_demo, mode)[2]
            ax[2].plot(uv[:, 0], uv[:, 1], ".", ms=2, c=c)
    ax[0].set(xlabel="RMS tái chiếu trên ảnh hiệu chuẩn (px)", ylabel="|sai số fx| (%)", title="RMS thấp ≠ f đúng")
    ax[1].set(xlabel="RMS trên ảnh kiểm tra phủ đều (px)", ylabel="|sai số fx| (%)", title="Kiểm tra trên ảnh phủ đều")
    ax[2].set(xlim=(0, W), ylim=(H, 0), title="Vị trí góc bàn cờ: center (đỏ) / full (xanh)", aspect="equal")
    for a in ax[:2]:
        a.legend()
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(RES / "fig_stretch_ST3.png", dpi=120)
    return 0


if __name__ == "__main__":
    sys.exit(main())
