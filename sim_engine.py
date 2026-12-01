import numpy as np
from dataclasses import dataclass
from typing import Literal, Dict, Any, Tuple


@dataclass
class RobotParams:
    # Geometri & Dinamika Robot
    r: float = 0.05       # Jari-jari roda (m)
    L: float = 0.30       # Jarak antar roda / wheelbase (m)
    m: float = 5.0        # Massa total robot (kg)
    I: float = 0.15       # Momen inersia robot (kg.m^2)

    # Parameter Motor DC (12V)
    V_max: float = 12.0   # Tegangan suplai maksimum (V)
    R: float = 2.0        # Resistansi jangkar (Ohm)
    La: float = 0.005     # Induktansi jangkar (H)
    Kt: float = 0.1       # Konstanta torsi (N.m/A)
    Ke: float = 0.1       # Konstanta back-EMF (V.s/rad)
    J: float = 0.01       # Inersia ekuivalen roda + rotor (kg.m^2)
    b: float = 0.005      # Koefisien gesekan viskos (N.m.s/rad)


@dataclass
class ControlParams:
    # Kontroler Kinematik (Kanayama)
    Kx: float = 1.5
    Ky: float = 2.0
    Ktheta: float = 2.0

    # Kontroler PI Kecepatan Roda
    Kp: float = 2.0
    Ki: float = 5.0


@dataclass
class SimConfig:
    trajectory_type: Literal["straight", "circle", "sinusoid", "figure8"] = "straight"
    duration: float = 10.0
    dt: float = 0.005

    # Referensi lintasan
    v_ref: float = 0.5            # Kecepatan linier referensi (m/s)
    circle_radius: float = 1.5    # Radius lingkaran (m)

    # Kondisi awal robot (x0, y0, theta0_deg)
    x0: float = 0.0
    y0: float = 0.0
    theta0_deg: float = 0.0

    # Gangguan beban (Load Disturbance)
    dist_start: float = 4.0
    dist_end: float = 6.0
    tau_load_R: float = 0.0       # Torsi beban roda kanan (N.m)
    tau_load_L: float = 0.0       # Torsi beban roda kiri (N.m)


def wrap_to_pi(angle: float) -> float:
    return (angle + np.pi) % (2 * np.pi) - np.pi


def get_reference(t: float, cfg: SimConfig) -> Tuple[float, float, float, float, float]:
    """Mengembalikan (x_ref, y_ref, theta_ref, v_ref, omega_ref) pada waktu t."""
    v_r = cfg.v_ref
    if cfg.trajectory_type == "straight":
        x_r = v_r * t
        y_r = 0.0
        theta_r = 0.0
        omega_r = 0.0
    elif cfg.trajectory_type == "circle":
        R_c = max(cfg.circle_radius, 0.1)
        omega_r = v_r / R_c
        # Mulai dari (0, 0) menghadap sumbu +X, pusat lingkaran di (0, R_c)
        x_r = R_c * np.sin(omega_r * t)
        y_r = R_c * (1.0 - np.cos(omega_r * t))
        theta_r = wrap_to_pi(omega_r * t)
    elif cfg.trajectory_type == "sinusoid":
        # Gelombang S: belok kiri dan kanan bergantian
        A = 0.8
        k = 0.8
        vx = v_r
        x_r = vx * t
        y_r = A * np.sin(k * x_r)
        dy_dx = A * k * np.cos(k * x_r)
        d2y_dx2 = -A * (k**2) * np.sin(k * x_r)
        theta_r = wrap_to_pi(np.arctan2(dy_dx, 1.0))
        v_r = vx * np.sqrt(1.0 + dy_dx**2)
        omega_r = vx * d2y_dx2 / (1.0 + dy_dx**2)
    else:  # figure8 (Angka 8 / Lissajous)
        R_c = max(cfg.circle_radius, 0.5)
        w0 = v_r / R_c
        x_r = R_c * np.sin(w0 * t)
        y_r = R_c * np.sin(2.0 * w0 * t) * 0.5
        dx = R_c * w0 * np.cos(w0 * t)
        dy = R_c * w0 * np.cos(2.0 * w0 * t)
        ddx = -R_c * (w0**2) * np.sin(w0 * t)
        ddy = -2.0 * R_c * (w0**2) * np.sin(2.0 * w0 * t)
        theta_r = wrap_to_pi(np.arctan2(dy, dx))
        v_r = float(np.hypot(dx, dy))
        denom = max(dx**2 + dy**2, 1e-6)
        omega_r = float((dx * ddy - dy * ddx) / denom)
    return x_r, y_r, theta_r, v_r, omega_r


def run_simulation(
    robot: RobotParams,
    ctrl: ControlParams,
    cfg: SimConfig,
) -> Dict[str, Any]:
    n_steps = int(np.floor(cfg.duration / cfg.dt)) + 1
    t_arr = np.linspace(0.0, cfg.duration, n_steps)

    # Matriks inersia ekuivalen 2x2 untuk [d_omega_R/dt, d_omega_L/dt]
    M11 = robot.J + (robot.m * robot.r**2) / 4.0 + (robot.I * robot.r**2) / (robot.L**2)
    M12 = (robot.m * robot.r**2) / 4.0 - (robot.I * robot.r**2) / (robot.L**2)
    M_mat = np.array([[M11, M12], [M12, M11]])
    M_inv = np.linalg.inv(M_mat)

    # State: [x, y, theta, omega_R, omega_L, i_R, i_L]
    state = np.array([
        cfg.x0,
        cfg.y0,
        np.deg2rad(cfg.theta0_deg),
        0.0,
        0.0,
        0.0,
        0.0,
    ], dtype=float)

    # Integral error untuk PI kecepatan roda
    int_e_R = 0.0
    int_e_L = 0.0

    # Penyimpanan hasil
    x_hist = np.zeros(n_steps)
    y_hist = np.zeros(n_steps)
    theta_hist = np.zeros(n_steps)
    wR_hist = np.zeros(n_steps)
    wL_hist = np.zeros(n_steps)

    x_ref_hist = np.zeros(n_steps)
    y_ref_hist = np.zeros(n_steps)
    theta_ref_hist = np.zeros(n_steps)
    wR_ref_hist = np.zeros(n_steps)
    wL_ref_hist = np.zeros(n_steps)

    VR_hist = np.zeros(n_steps)
    VL_hist = np.zeros(n_steps)
    tau_load_R_hist = np.zeros(n_steps)
    tau_load_L_hist = np.zeros(n_steps)

    def dynamics(s: np.ndarray, V_R: float, V_L: float, t_load_R: float, t_load_L: float) -> np.ndarray:
        _, _, th, w_R, w_L, i_R, i_L = s

        v = (robot.r / 2.0) * (w_R + w_L)
        omega = (robot.r / robot.L) * (w_R - w_L)

        dx = v * np.cos(th)
        dy = v * np.sin(th)
        dth = omega

        di_R = (V_R - robot.R * i_R - robot.Ke * w_R) / robot.La
        di_L = (V_L - robot.R * i_L - robot.Ke * w_L) / robot.La

        tau_R = robot.Kt * i_R
        tau_L = robot.Kt * i_L

        rhs = np.array([
            tau_R - robot.b * w_R - t_load_R,
            tau_L - robot.b * w_L - t_load_L,
        ])
        dw = M_inv @ rhs

        return np.array([dx, dy, dth, dw[0], dw[1], di_R, di_L])

    for k in range(n_steps):
        t = t_arr[k]
        x, y, th, w_R, w_L, _, _ = state

        # 1. Referensi lintasan
        x_r, y_r, th_r, v_r, omega_r = get_reference(t, cfg)

        # 2. Kontroler Kinematik (Kanayama)
        dx_g = x_r - x
        dy_g = y_r - y
        e_x = np.cos(th) * dx_g + np.sin(th) * dy_g
        e_y = -np.sin(th) * dx_g + np.cos(th) * dy_g
        e_th = wrap_to_pi(th_r - th)

        v_cmd = v_r * np.cos(e_th) + ctrl.Kx * e_x
        omega_cmd = omega_r + v_r * (ctrl.Ky * e_y + ctrl.Ktheta * np.sin(e_th))

        w_R_ref = (v_cmd + (robot.L / 2.0) * omega_cmd) / robot.r
        w_L_ref = (v_cmd - (robot.L / 2.0) * omega_cmd) / robot.r

        # 3. Kontroler PI Kecepatan Roda + Anti-windup
        e_wR = w_R_ref - w_R
        e_wL = w_L_ref - w_L

        V_R_unsat = ctrl.Kp * e_wR + ctrl.Ki * int_e_R
        V_L_unsat = ctrl.Kp * e_wL + ctrl.Ki * int_e_L

        V_R = float(np.clip(V_R_unsat, -robot.V_max, robot.V_max))
        V_L = float(np.clip(V_L_unsat, -robot.V_max, robot.V_max))

        # Anti-windup clamping
        if abs(V_R_unsat) <= robot.V_max or (V_R_unsat * e_wR < 0):
            int_e_R += e_wR * cfg.dt
        if abs(V_L_unsat) <= robot.V_max or (V_L_unsat * e_wL < 0):
            int_e_L += e_wL * cfg.dt

        # 4. Gangguan beban
        if cfg.dist_start <= t <= cfg.dist_end:
            t_load_R = cfg.tau_load_R
            t_load_L = cfg.tau_load_L
        else:
            t_load_R = 0.0
            t_load_L = 0.0

        # Simpan histori
        x_hist[k] = x
        y_hist[k] = y
        theta_hist[k] = wrap_to_pi(th)
        wR_hist[k] = w_R
        wL_hist[k] = w_L

        x_ref_hist[k] = x_r
        y_ref_hist[k] = y_r
        theta_ref_hist[k] = th_r
        wR_ref_hist[k] = w_R_ref
        wL_ref_hist[k] = w_L_ref

        VR_hist[k] = V_R
        VL_hist[k] = V_L
        tau_load_R_hist[k] = t_load_R
        tau_load_L_hist[k] = t_load_L

        # 5. Integrasi RK4
        if k < n_steps - 1:
            k1 = dynamics(state, V_R, V_L, t_load_R, t_load_L)
            k2 = dynamics(state + 0.5 * cfg.dt * k1, V_R, V_L, t_load_R, t_load_L)
            k3 = dynamics(state + 0.5 * cfg.dt * k2, V_R, V_L, t_load_R, t_load_L)
            k4 = dynamics(state + cfg.dt * k3, V_R, V_L, t_load_R, t_load_L)
            state = state + (cfg.dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

    # Evaluasi Tracking Error
    e_pos = np.sqrt((x_ref_hist - x_hist)**2 + (y_ref_hist - y_hist)**2)
    e_theta = np.array([wrap_to_pi(tr - ta) for tr, ta in zip(theta_ref_hist, theta_hist)])
    e_wR = wR_ref_hist - wR_hist
    e_wL = wL_ref_hist - wL_hist

    metrics = {
        "rmse_pos_m": float(np.sqrt(np.mean(e_pos**2))),
        "max_pos_m": float(np.max(e_pos)),
        "rmse_theta_deg": float(np.rad2deg(np.sqrt(np.mean(e_theta**2)))),
        "max_theta_deg": float(np.rad2deg(np.max(np.abs(e_theta)))),
        "rmse_wR_rads": float(np.sqrt(np.mean(e_wR**2))),
        "rmse_wL_rads": float(np.sqrt(np.mean(e_wL**2))),
        "ise_pos": float(np.trapezoid(e_pos**2, t_arr)),
        "ise_theta": float(np.trapezoid(e_theta**2, t_arr)),
    }

    return {
        "t": t_arr,
        "x": x_hist,
        "y": y_hist,
        "theta": theta_hist,
        "wR": wR_hist,
        "wL": wL_hist,
        "x_ref": x_ref_hist,
        "y_ref": y_ref_hist,
        "theta_ref": theta_ref_hist,
        "wR_ref": wR_ref_hist,
        "wL_ref": wL_ref_hist,
        "VR": VR_hist,
        "VL": VL_hist,
        "tau_load_R": tau_load_R_hist,
        "tau_load_L": tau_load_L_hist,
        "e_pos": e_pos,
        "e_theta_deg": np.rad2deg(e_theta),
        "e_wR": e_wR,
        "e_wL": e_wL,
        "metrics": metrics,
    }
