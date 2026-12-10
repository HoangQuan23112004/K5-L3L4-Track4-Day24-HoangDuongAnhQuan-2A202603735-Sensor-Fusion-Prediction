"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x_arr = np.asarray(x, dtype=float)
    P_arr = np.asarray(P, dtype=float)
    ds_f = float(ds)
    dtheta_f = float(dtheta)
    Q_u = odom_cov(ds_f, dtheta_f) if cov is None else np.asarray(cov, dtype=float)
    theta = float(x_arr[2])
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    x_new = np.array(
        [x_arr[0] + ds_f * c, x_arr[1] + ds_f * s, float(wrap(theta + dtheta_f))],
        dtype=float,
    )
    F = np.array(
        [[1.0, 0.0, -ds_f * s], [0.0, 1.0, ds_f * c], [0.0, 0.0, 1.0]],
        dtype=float,
    )
    G = np.array([[c, 0.0], [s, 0.0], [0.0, 1.0]], dtype=float)
    P_new = F @ P_arr @ F.T + G @ Q_u @ G.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x_arr = np.asarray(x, dtype=float)
    P_arr = np.asarray(P, dtype=float)
    z_arr = np.asarray(z, dtype=float)
    b_arr = np.asarray(beacon, dtype=float)
    R_arr = np.asarray(R, dtype=float)
    dx = float(b_arr[0] - x_arr[0])
    dy = float(b_arr[1] - x_arr[1])
    q = dx * dx + dy * dy
    if q <= 1e-18:
        raise ValueError("Beacon trùng pose không có bearing")
    r = float(np.sqrt(q))
    z_hat = np.array([r, float(wrap(np.arctan2(dy, dx) - x_arr[2]))], dtype=float)
    nu = np.array([z_arr[0] - z_hat[0], float(wrap(z_arr[1] - z_hat[1]))], dtype=float)
    H = np.array(
        [[-dx / r, -dy / r, 0.0], [dy / q, -dx / q, -1.0]],
        dtype=float,
    )
    S = H @ P_arr @ H.T + R_arr
    S = 0.5 * (S + S.T)
    det = float(S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0])
    if abs(det) <= 1e-18:
        K = np.linalg.solve(S, H @ P_arr).T
    else:
        inv_S = np.array([[S[1, 1], -S[0, 1]], [-S[1, 0], S[0, 0]]], dtype=float) / det
        K = (P_arr @ H.T) @ inv_S
    x_new = x_arr + K @ nu
    x_new[2] = float(wrap(x_new[2]))
    I_KH = np.eye(3) - K @ H
    P_new = I_KH @ P_arr @ I_KH.T + K @ R_arr @ K.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu_arr = np.asarray(nu, dtype=float)
    S_arr = np.asarray(S, dtype=float)
    if nu_arr.shape == (2,) and S_arr.shape == (2, 2):
        det = float(S_arr[0, 0] * S_arr[1, 1] - S_arr[0, 1] * S_arr[1, 0])
        if abs(det) > 1e-18:
            n0, n1 = float(nu_arr[0]), float(nu_arr[1])
            return float(
                (n0 * (S_arr[1, 1] * n0 - S_arr[0, 1] * n1)
                 + n1 * (-S_arr[1, 0] * n0 + S_arr[0, 0] * n1))
                / det
            )
    return float(nu_arr @ np.linalg.solve(S_arr, nu_arr))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    err = np.asarray(error, dtype=float).copy()
    err[2] = float(wrap(err[2]))
    P_arr = np.asarray(P, dtype=float)
    return float(err @ np.linalg.solve(P_arr, err))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    if not use_gyro:
        return [
            {
                "t": float(o["t"]),
                "dt": float(o["dt"]),
                "ds": float(o["ds"]),
                "dtheta": float(o["dtheta"]),
                "cov": np.asarray(o["cov"], dtype=float).copy(),
            }
            for o in odom
        ]
    gt = np.asarray(gyro["t"], dtype=float)
    gr = np.asarray(gyro["rate"], dtype=float)
    gvar = float(gyro["variance"])
    n_g = len(gt)

    def _interp_weights(u: float):
        if u <= gt[0]:
            return ((0, 1.0),)
        if u >= gt[-1]:
            return ((n_g - 1, 1.0),)
        idx = int(np.searchsorted(gt, u, side="right")) - 1
        alpha = (u - gt[idx]) / (gt[idx + 1] - gt[idx])
        if alpha <= 0.0:
            return ((idx, 1.0),)
        if alpha >= 1.0:
            return ((idx + 1, 1.0),)
        return ((idx, 1.0 - alpha), (idx + 1, alpha))

    fused = []
    for o in odom:
        t_end = float(o["t"])
        dt = float(o["dt"])
        t_start = t_end - dt
        i0 = int(np.searchsorted(gt, t_start, side="right"))
        i1 = int(np.searchsorted(gt, t_end, side="left"))
        ts = [t_start]
        reps = [_interp_weights(t_start)]
        for k in range(i0, i1):
            ts.append(float(gt[k]))
            reps.append(((k, 1.0),))
        ts.append(t_end)
        reps.append(_interp_weights(t_end))

        sample_w: dict[int, float] = {}
        for m in range(len(ts) - 1):
            half_h = 0.5 * (ts[m + 1] - ts[m])
            if half_h <= 0.0:
                continue
            for k, c in reps[m]:
                sample_w[k] = sample_w.get(k, 0.0) + half_h * c
            for k, c in reps[m + 1]:
                sample_w[k] = sample_w.get(k, 0.0) + half_h * c

        dtheta = sum(w * float(gr[k]) for k, w in sample_w.items())
        var_dtheta = gvar * sum(w * w for w in sample_w.values())
        cov = np.asarray(o["cov"], dtype=float).copy()
        cov[0, 1] = 0.0
        cov[1, 0] = 0.0
        cov[1, 1] = float(var_dtheta)
        fused.append(
            {
                "t": t_end,
                "dt": dt,
                "ds": float(o["ds"]),
                "dtheta": float(dtheta),
                "cov": cov,
            }
        )
    return fused
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times_arr = np.asarray(times, dtype=float)
    poses_arr = np.asarray(poses, dtype=float)
    t_f = float(t)
    if t_f <= times_arr[0]:
        out = poses_arr[0].copy()
        out[2] = float(wrap(out[2]))
        return out
    if t_f >= times_arr[-1]:
        out = poses_arr[-1].copy()
        out[2] = float(wrap(out[2]))
        return out
    i = int(np.searchsorted(times_arr, t_f, side="right")) - 1
    if nearest:
        idx = i if (t_f - times_arr[i]) <= (times_arr[i + 1] - t_f) else i + 1
        out = poses_arr[idx].copy()
        out[2] = float(wrap(out[2]))
        return out
    alpha = (t_f - times_arr[i]) / (times_arr[i + 1] - times_arr[i])
    xy = (1.0 - alpha) * poses_arr[i, :2] + alpha * poses_arr[i + 1, :2]
    dtheta = float(wrap(poses_arr[i + 1, 2] - poses_arr[i, 2]))
    theta = float(wrap(poses_arr[i, 2] + alpha * dtheta))
    return np.array([xy[0], xy[1], theta], dtype=float)
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    cand_taus = np.linspace(0.0, 0.2, 21) if taus is None else np.asarray(taus, dtype=float)
    odom_raw = data["odom"]
    if not odom_raw:
        return float(cand_taus[0])
    t_limit = min(18.0, float(odom_raw[-1]["t"]))
    odom_sub = [o for o in odom_raw if float(o["t"]) <= t_limit + 1e-9]
    if "gyro" in data and data["gyro"] is not None:
        odom_used = fuse_gyro(odom_sub, data["gyro"], use_gyro=True)
    else:
        odom_used = odom_sub
    beacons = np.asarray(data["beacons"], dtype=float)
    init_pose = np.asarray(data["initial_pose"], dtype=float)
    init_cov = np.asarray(data["initial_cov"], dtype=float)
    raw_scans = data["scans"]

    best_tau = float(cand_taus[0])
    best_score = float("inf")
    for tau in cand_taus:
        tau_f = float(tau)
        scans = []
        for idx, scan in enumerate(raw_scans):
            st = float(scan["t"]) - tau_f
            if 0.0 <= st <= t_limit + 1e-9:
                scans.append((st, idx, scan))
        scans.sort(key=lambda s: (s[0], s[1]))

        x = init_pose.copy()
        P = init_cov.copy()
        nises = []
        j = 0
        for o in odom_used:
            t_end = float(o["t"])
            dt = float(o["dt"])
            cursor = t_end - dt
            while j < len(scans) and scans[j][0] <= t_end + 1e-10:
                st, _, scan = scans[j]
                if st + 1e-9 < cursor:
                    j += 1
                    continue
                frac = max(0.0, (st - cursor) / dt)
                if frac > 0.0:
                    x, P = ekf_predict(
                        x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac
                    )
                cursor = st
                R = scan["R"]
                for bid, z in zip(scan["beacon_ids"], scan["z"]):
                    x, P, nu, S = beacon_update(x, P, z, beacons[int(bid)], R)
                    nises.append(nis_statistic(nu, S))
                j += 1
            frac = max(0.0, (t_end - cursor) / dt)
            if frac > 0.0:
                x, P = ekf_predict(
                    x, P, o["ds"] * frac, o["dtheta"] * frac, o["cov"] * frac
                )
        score = float(np.mean(nises)) if nises else float("inf")
        if score < best_score:
            best_score = score
            best_tau = tau_f
    return best_tau
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    cost_arr = np.asarray(cost, dtype=float)
    if cost_arr.ndim != 2:
        raise ValueError("Ma trận chi phí phải có 2 chiều")
    n, m = cost_arr.shape
    if n == 0 or m == 0:
        return [], list(range(n)), list(range(m))
    gate_f = float(gate)
    valid = np.isfinite(cost_arr) & (cost_arr >= 0.0) & (cost_arr <= gate_f)
    dummy_cost = (n + 1) * max(1.0, gate_f) + 1.0
    big_cost = (n + 1) * dummy_cost
    aug = np.full((n, m + n), big_cost, dtype=float)
    aug[:, :m] = np.where(valid, cost_arr, big_cost)
    for i in range(n):
        aug[i, m + i] = dummy_cost
    rows, cols = hungarian_numpy(aug)
    pairs = [
        (int(r), int(c))
        for r, c in zip(rows, cols)
        if c < m and valid[r, c]
    ]
    matched_r = {r for r, _ in pairs}
    matched_c = {c for _, c in pairs}
    unmatched_rows = [i for i in range(n) if i not in matched_r]
    unmatched_cols = [j for j in range(m) if j not in matched_c]
    return pairs, unmatched_rows, unmatched_cols
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x_arr = np.asarray(x4, dtype=float)
    t_arr = np.asarray(times, dtype=float)
    return x_arr[:2] + t_arr[:, None] * x_arr[2:4]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    if not history:
        return 0.0
    recent = history[-15:]
    ts = []
    angles = []
    for t_val, state in recent:
        vx = float(state[2])
        vy = float(state[3])
        if vx * vx + vy * vy >= 0.15**2:
            ts.append(float(t_val))
            angles.append(float(np.arctan2(vy, vx)))
    if len(ts) < 2:
        return 0.0
    ts_arr = np.asarray(ts, dtype=float)
    ang_arr = np.unwrap(np.asarray(angles, dtype=float))
    dt = ts_arr - ts_arr.mean()
    denom = float(dt @ dt)
    if denom <= 1e-12:
        return 0.0
    return float(dt @ (ang_arr - ang_arr.mean()) / denom)
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x_arr = np.asarray(x4, dtype=float)
    t_arr = np.asarray(times, dtype=float)
    w = float(omega)
    if abs(w) < 1e-5:
        a = w * t_arr
        sin_over_w = t_arr * (1.0 - (a * a) / 6.0)
        one_minus_cos_over_w = t_arr * (0.5 * a - (a * a * a) / 24.0)
        dx = x_arr[2] * sin_over_w - x_arr[3] * one_minus_cos_over_w
        dy = x_arr[2] * one_minus_cos_over_w + x_arr[3] * sin_over_w
        return np.column_stack((x_arr[0] + dx, x_arr[1] + dy))
    a = w * t_arr
    dx = (x_arr[2] * np.sin(a) + x_arr[3] * (np.cos(a) - 1.0)) / w
    dy = (x_arr[2] * (1.0 - np.cos(a)) + x_arr[3] * np.sin(a)) / w
    return np.column_stack((x_arr[0] + dx, x_arr[1] + dy))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    x_arr = np.asarray(x4, dtype=float)
    t_arr = np.asarray(times, dtype=float)
    return np.tile(x_arr[:2], (len(t_arr), 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    p_arr = np.asarray(pred, dtype=float)
    g_arr = np.asarray(gt, dtype=float)
    err = np.linalg.norm(p_arr - g_arr, axis=-1)
    if err.ndim == 1:
        ade = float(np.mean(err))
        fde = float(err[-1])
        miss = float(fde > float(miss_threshold))
    else:
        ade = float(np.mean(err))
        fde_arr = err[:, -1]
        fde = float(np.mean(fde_arr))
        miss = float(np.mean(fde_arr > float(miss_threshold)))
    return {"ade": ade, "fde": fde, "miss": miss}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    arr = np.asarray(nu, dtype=float)
    if arr.ndim == 1:
        arr = arr[:, None]
    n_samples, n_channels = arr.shape
    lags = int(max_lag)
    acfs = np.zeros((n_channels, lags), dtype=float)
    for ch in range(n_channels):
        y = arr[:, ch] - float(np.mean(arr[:, ch]))
        denom = float(y @ y)
        if denom <= 1e-15:
            continue
        for k in range(1, lags + 1):
            if k < n_samples:
                acfs[ch, k - 1] = float(y[:-k] @ y[k:]) / denom
    acf = np.mean(acfs, axis=0) if n_channels > 0 else np.zeros(lags, dtype=float)
    bound = 1.96 / np.sqrt(n_samples) if n_samples > 0 else float("inf")
    outside = int(np.sum(np.abs(acf) > bound))
    fraction_outside = float(outside / lags) if lags > 0 else 0.0
    fail = bool(outside >= max(1, int(np.ceil(0.2 * lags)))) if lags > 0 else False
    return {
        "autocorrelation": acf,
        "bound": float(bound),
        "outside": outside,
        "fraction_outside": fraction_outside,
        "fail": fail,
    }
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    s_arr = np.asarray(scores, dtype=float)
    nu_f = float(nu)
    h_f = float(h)
    g = np.zeros(len(s_arr), dtype=float)
    cur = 0.0
    for i, s in enumerate(s_arr):
        cur = max(0.0, cur + float(s) - nu_f)
        g[i] = cur
    alarms = g > h_f
    return {"g": g, "alarms": alarms}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    t = np.asarray(diag["t"], dtype=float)
    if len(t) == 0:
        out = {"fault": "none", "onset": None}
        if return_trace:
            out["events"] = []
        return out

    channels = (
        ("wheel_residual", "wheel_slip", 1e-3),
        ("gyro_residual", "gyro_drift", 1e-3),
        ("time_residual", "lidar_jump", 5e-3),
    )
    t_base_end = float(t[0]) + min(10.0, float(t[-1] - t[0]) / 3.0)
    base_mask = t <= t_base_end + 1e-9
    if not np.any(base_mask):
        base_mask = np.ones(len(t), dtype=bool)

    z_map: dict[str, np.ndarray] = {}
    c_map: dict[str, float] = {}
    for key, fault_name, floor in channels:
        vals = np.asarray(diag[key], dtype=float)
        base_vals = vals[base_mask]
        med = float(np.median(base_vals))
        mad = float(np.median(np.abs(base_vals - med)))
        scale = max(1.4826 * mad, floor)
        z_map[fault_name] = (vals - med) / scale
        # AR(1) long-run variance factor accounts for sliding-chord autocorrelation.
        vc = base_vals - float(np.mean(base_vals))
        den = float(vc @ vc)
        if den > 1e-15 and len(vc) > 2:
            rho = float(np.clip((vc[:-1] @ vc[1:]) / den, 0.0, 0.88))
            c_map[fault_name] = (1.0 + rho) / (1.0 - rho)
        else:
            c_map[fault_name] = 1.0

    events: list[dict] = []
    h_f = float(h)
    if method == "cusum":
        nu_ref = 1.25
        for _, fault_name, _ in channels:
            z = z_map[fault_name]
            c = c_map[fault_name]
            pos = cusum(z / c, nu=nu_ref / c, h=h_f)["alarms"]
            neg = cusum(-z / c, nu=nu_ref / c, h=h_f)["alarms"]
            alarms = pos | neg
            prev = False
            for idx, flag in enumerate(alarms):
                if flag and not prev:
                    events.append({"fault": fault_name, "onset": float(t[idx])})
                prev = bool(flag)
        events.sort(key=lambda e: e["onset"])
    elif method in ("window", "nis"):
        nis = np.asarray(diag["nis"], dtype=float)
        w = max(1, int(window))
        padded = np.concatenate((np.full(w - 1, 2.0), nis))
        csum = np.cumsum(np.concatenate(([0.0], padded)))
        win_nis = (csum[w:] - csum[:-w]) / float(w)
        alarms = win_nis > h_f
        prev = False
        for idx, flag in enumerate(alarms):
            if flag and not prev:
                start = max(0, idx - w + 1)
                scores = {}
                for _, fault_name, _ in channels:
                    win_score = float(np.max(np.abs(z_map[fault_name][start : idx + 1])))
                    if fault_name == "lidar_jump":
                        hist_max = float(np.max(np.abs(z_map[fault_name][: idx + 1])))
                        scores[fault_name] = hist_max if hist_max > 10.0 else win_score
                    else:
                        scores[fault_name] = win_score
                best_fault = max(scores, key=lambda k: scores[k])
                events.append({"fault": best_fault, "onset": float(t[idx])})
            prev = bool(flag)
    else:
        raise ValueError(f"Phương pháp chẩn đoán không hợp lệ: {method}")

    if events:
        out = {"fault": events[0]["fault"], "onset": events[0]["onset"]}
    else:
        out = {"fault": "none", "onset": None}
    if return_trace:
        out["events"] = events
    return out
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    va = float(var_a)
    vb = float(var_b)
    if va <= 0.0 or vb <= 0.0 or not (np.isfinite(va) and np.isfinite(vb)):
        raise ValueError("Phương sai phải dương và hữu hạn")
    ta = float(wrap(theta_a))
    tb = float(wrap(theta_b))
    if np.isclose(va, vb, rtol=1e-12, atol=1e-15):
        w = 0.5
    elif va < vb:
        w = 1.0
    else:
        w = 0.0
    inv_var = w / va + (1.0 - w) / vb
    var_ci = 1.0 / inv_var
    alpha = var_ci * ((1.0 - w) / vb)
    theta_ci = float(wrap(ta + alpha * float(wrap(tb - ta))))
    return theta_ci, float(var_ci)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    x_arr = np.asarray(x, dtype=float)
    P_arr = np.asarray(P, dtype=float)
    z_arr = np.asarray(z, dtype=float)
    H_arr = np.asarray(H, dtype=float)
    R_arr = np.asarray(R, dtype=float)
    F_arr = np.asarray(F, dtype=float)
    Q_arr = np.asarray(Q, dtype=float)
    F_inv = np.linalg.inv(F_arr)
    P_minus_Q = P_arr - Q_arr
    P_minus_Q = 0.5 * (P_minus_Q + P_minus_Q.T)
    if np.linalg.eigvalsh(P_minus_Q).min() < -1e-10:
        raise ValueError("P - Q phải bán xác định dương")
    x_old = F_inv @ x_arr
    P_old = F_inv @ P_minus_Q @ F_inv.T
    P_old = 0.5 * (P_old + P_old.T)
    nu = z_arr - H_arr @ x_old
    S = H_arr @ P_old @ H_arr.T + R_arr
    S = 0.5 * (S + S.T)
    cross = F_arr @ P_old @ H_arr.T
    W = np.linalg.solve(S, cross.T).T
    x_new = x_arr + W @ nu
    P_new = P_arr - W @ S @ W.T
    P_new = 0.5 * (P_new + P_new.T)
    return x_new, P_new
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    slopes_arr = np.asarray(slopes, dtype=float)
    rng = np.random.default_rng(int(seed))
    t = np.arange(0.0, 120.0 + 1e-9, 0.1)
    noise = rng.normal(0.0, 1.0, len(t))
    onset = 10.0
    elapsed = np.maximum(0.0, t - onset)
    delays = np.empty(len(slopes_arr), dtype=float)
    for i, slope in enumerate(slopes_arr):
        scores = noise + float(slope) * elapsed
        res = cusum(scores)
        hits = np.flatnonzero(res["alarms"] & (t >= onset))
        delays[i] = float(t[hits[0]] - onset) if len(hits) > 0 else float("inf")
    return {"slopes": slopes_arr.copy(), "delay": delays}
    # END BONUS
