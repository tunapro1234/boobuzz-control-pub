#!/usr/bin/env python3
"""
Empirically Calibrated Flywheel Plant Simulator & 2-Part Stress-Test Suite
(FTC 25577 Zaganos — Shooter FSA / Detector x Post-Detection Controller Benchmark)

Calibrated directly from Dec 18-19 2026 real robot logs:
- tuner-20261218-1308/20261218-040447-summary.txt
- Q2, Q8, Q14 Oto, Q20, Q25 real tournament match CSVs (ayarlar_export.json)

Self-contained simulator. Replays optional raw match CSVs if SHOOTER_RAW_LOGS_DIR
is set; otherwise loads the pre-calibrated empirical ball-pulse bank from sim_results.json.
"""

import csv
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import minimize

# =============================================================================
# 1. Empirically Calibrated Plant & Deployed Controller Constants (Dec 19 2026)
# =============================================================================
# Optional path to raw tournament match CSV archive (leave unset to use pre-fitted pulses)
VERI_DIR = os.environ.get("SHOOTER_RAW_LOGS_DIR", "")
Q25_OTO_CSV = (
    os.path.join(
        VERI_DIR,
        "2026-12-19_162119/zaganos/runs/20261219-070446-Oto_-_6_KIRMIZI_SAG_2T_2P_SAG_PARK_.csv",
    )
    if VERI_DIR
    else ""
)
Q14_OTO_CSV = (
    os.path.join(
        VERI_DIR,
        "2026-12-19_150112/zaganos/runs/20261219-055116-Oto_-_6_KIRMIZI_SAG_2T_2P_SAG_PARK_.csv",
    )
    if VERI_DIR
    else ""
)
Q20_OTO_CSV = (
    os.path.join(
        VERI_DIR,
        "2026-12-19_162119/zaganos/runs/20261219-063006-Oto_-_6_MAVI_SAG_2T_2P_SAG_PARK_.csv",
    )
    if VERI_DIR
    else ""
)

# Exact deployed Shooter.java parameters (Dec 19 ayarlar_export.json)
NOM_KS = 0.2627662833675135
NOM_KV = 0.00028124807231369616
NOM_KP = 0.0023588382721509656
NOM_KI = 0.0005
NOM_KQ = 0.000465091697056181
NOM_L_CTRL = 0.053
NOM_B0 = 4462.5
NOM_TAU_F = 0.028
NOM_TAU_COAST = 0.79
NOM_L_PLANT = 0.038
NOM_IZONE = 30.0
NOM_IRESET = 120.0
NOM_V_MIN = 9.0
NOM_V_MAX = 14.0
NOM_V_NOM = 12.0

SAFE_WINDOW_RPM = 64.3  # ±64.3 RPM @ ~50 in (1403 RPM) from M7 RK4 model
TARGET_RPM = 1403.0
BURST_SPACING_S = 0.205


# =============================================================================
# 2. Continuous-Time 1 ms Sub-Stepped Flywheel Plant
# =============================================================================
@dataclass
class ScenarioConfig:
    name: str
    noise_mult: float = 1.0
    v_start: float = 11.5
    v_end: float = 10.5
    heavy_sag: bool = False
    v_noise_std: float = 0.06
    l_plant: float = NOM_L_PLANT
    dt_mean: float = 0.024
    dt_std: float = 0.003
    dt_min: float = 0.016
    dt_max: float = 0.036
    dt_uniform_range: Optional[Tuple[float, float]] = None
    b0_scale: float = 1.0
    burst_spacing: float = BURST_SPACING_S


SCENARIOS: List[ScenarioConfig] = [
    ScenarioConfig(
        name="S0_Nominal",
        noise_mult=1.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=0.038,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=1.0,
    ),
    ScenarioConfig(
        name="S1_Noise2x",
        noise_mult=2.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=0.038,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=1.0,
    ),
    ScenarioConfig(
        name="S2_Noise3x",
        noise_mult=3.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=0.038,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=1.0,
    ),
    ScenarioConfig(
        name="S3_HeavySag",
        noise_mult=1.0,
        v_start=12.0,
        v_end=8.6,
        heavy_sag=True,
        v_noise_std=0.14,
        l_plant=0.038,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=1.0,
    ),
    ScenarioConfig(
        name="S4_LagJitter",
        noise_mult=1.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=0.053,  # +15 ms delay mismatch
        dt_mean=0.031,
        dt_std=0.007,
        dt_min=0.020,
        dt_max=0.042,
        dt_uniform_range=(0.020, 0.042),
        b0_scale=1.0,
    ),
    ScenarioConfig(
        name="S5_BeltSlip40",
        noise_mult=1.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=0.038,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=0.60,
    ),
]


def sample_loop_schedule(
    rng: np.random.Generator, duration: float, cfg: ScenarioConfig
) -> np.ndarray:
    """Generate realistic REV Control Hub loop timestamps t[0..M-1]."""
    ts = [0.0]
    t = 0.0
    while t < duration:
        if cfg.dt_uniform_range is not None:
            dt = float(rng.uniform(cfg.dt_uniform_range[0], cfg.dt_uniform_range[1]))
        else:
            dt = float(np.clip(rng.normal(cfg.dt_mean, cfg.dt_std), cfg.dt_min, cfg.dt_max))
        t += dt
        ts.append(t)
    return np.array(ts, dtype=np.float64)


def generate_encoder_noise(
    rng: np.random.Generator, ts: np.ndarray, noise_mult: float
) -> np.ndarray:
    """
    Generate realistic Cypher MAX encoder velocity noise calibrated to real logs:
    - 16 Hz 1x shaft-rev periodic ripple (A = 8.4 RPM -> Var = 35.28, lag-1 r_rip @ 24ms = -0.746)
    - White timing/quantization jitter (sigma_w = 13.23 RPM -> Var = 174.97)
    Combined at 1x: std = 14.50 RPM, lag-1 autocorr r = -0.125!
    Scaled cleanly by `noise_mult` for S1_Noise2x (29 RPM) and S2_Noise3x (43.5 RPM).
    """
    phi0 = rng.uniform(0.0, 2.0 * math.pi)
    ripple = 8.4 * np.sin(2.0 * math.pi * 16.0 * ts + phi0)
    white = rng.normal(0.0, 13.23, size=len(ts))
    return noise_mult * (ripple + white)


def generate_battery_profile(
    rng: np.random.Generator,
    ts_sub: np.ndarray,
    ts_loop: np.ndarray,
    cfg: ScenarioConfig,
    is_burst: bool,
    ball_times: Optional[List[float]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Generate true continuous battery voltage V_true(ts_sub) and 50 ms sampled raw V_meas(ts_loop).
    """
    n_sub = len(ts_sub)
    if is_burst:
        if cfg.heavy_sag:
            # S3_HeavySag: sudden 12.0 -> 8.6 V drivetrain sag mid-burst + rebound
            t_sag = (ball_times[0] + 0.08) if ball_times else 0.70
            t_sag += float(rng.uniform(-0.04, 0.06))
            dur_sag = float(rng.uniform(0.32, 0.48))
            v_true = np.full(n_sub, 12.0, dtype=np.float64)
            for i, t in enumerate(ts_sub):
                if t >= t_sag:
                    dt_s = t - t_sag
                    if dt_s < 0.06:
                        # fast 60 ms sag drop to 8.6 V
                        v_true[i] = 12.0 - 3.4 * (dt_s / 0.06)
                    elif dt_s < dur_sag:
                        v_true[i] = 8.6 + 0.25 * math.sin(2.0 * math.pi * 3.0 * dt_s)
                    elif dt_s < dur_sag + 0.14:
                        frac = (dt_s - dur_sag) / 0.14
                        v_true[i] = 8.6 + 2.7 * frac
                    else:
                        v_true[i] = 11.3
            # Add small load ripple during balls
            if ball_times:
                for tb in ball_times:
                    mask = (ts_sub >= tb) & (ts_sub <= tb + 0.12)
                    v_true[mask] -= 0.20 * np.sin(math.pi * (ts_sub[mask] - tb) / 0.12)
        else:
            # Nominal burst: smooth 11.5 -> 10.5 V sag + brief -0.25 V load dips on balls
            t0 = ball_times[0] - 0.10 if ball_times else 0.50
            t1 = ball_times[-1] + 0.20 if ball_times else 1.50
            frac = np.clip((ts_sub - t0) / max(0.2, t1 - t0), 0.0, 1.0)
            v_true = cfg.v_start + (cfg.v_end - cfg.v_start) * frac
            if ball_times:
                for tb in ball_times:
                    mask = (ts_sub >= tb) & (ts_sub <= tb + 0.12)
                    v_true[mask] -= 0.22 * np.sin(math.pi * (ts_sub[mask] - tb) / 0.12)
    else:
        # 120 s calm + driving profile: steady 11.8 V with realistic drivetrain sag events
        v_true = np.full(n_sub, 11.8, dtype=np.float64)
        # slow battery drift over 120 s
        v_true -= 0.45 * (ts_sub / max(1.0, ts_sub[-1]))
        # Inject drivetrain sag pulses every 3-7 s
        t_cur = 2.0
        while t_cur < ts_sub[-1] - 1.5:
            dur = float(rng.uniform(0.35, 0.90))
            if cfg.heavy_sag:
                depth = float(rng.uniform(2.2, 3.2))  # dips down to 8.6 - 9.4 V
            else:
                depth = float(rng.uniform(0.6, 1.4))  # moderate driving dips to ~10.2 - 11.0 V
            mask = (ts_sub >= t_cur) & (ts_sub <= t_cur + dur)
            phase = (ts_sub[mask] - t_cur) / dur
            # smooth trapezoidal/sine sag
            v_true[mask] -= depth * np.sin(math.pi * phase) ** 0.7
            t_cur += float(rng.uniform(3.2, 7.0))
        v_true = np.clip(v_true, 8.4, 12.8)

    # 50 ms raw V sampling (exact REV Control Hub Hubs.rawVoltage() 50 ms cache)
    v_meas = np.zeros(len(ts_loop), dtype=np.float64)
    last_sample_t = -1.0
    cached_v = float(v_true[0])
    dt_sub = ts_sub[1] - ts_sub[0]
    for i, t in enumerate(ts_loop):
        if t - last_sample_t >= 0.050 - 1e-9 or i == 0:
            sub_idx = min(n_sub - 1, int(round(t / dt_sub)))
            cached_v = float(v_true[sub_idx] + rng.normal(0.0, cfg.v_noise_std))
            last_sample_t = t
        v_meas[i] = cached_v
    return v_true, v_meas


def build_disturbance_array(
    ts_sub: np.ndarray,
    pulses: List[Tuple[float, float, float, float]],
) -> np.ndarray:
    """
    Build 1 ms disturbance deceleration array d_ball(t) [RPM/s].
    Each pulse = (t_onset, duration_s, area_rpm, skew_power).
    Shape: asymmetric raised pulse s(u) = (u^p * (1-u)^q) normalized so integral = area_rpm.
    """
    d = np.zeros(len(ts_sub), dtype=np.float64)
    dt_sub = ts_sub[1] - ts_sub[0]
    for (t_on, dur, area, skew) in pulses:
        i0 = max(0, int(math.floor(t_on / dt_sub)))
        i1 = min(len(ts_sub), int(math.ceil((t_on + dur) / dt_sub)) + 1)
        if i1 <= i0:
            continue
        u = (ts_sub[i0:i1] - t_on) / dur
        valid = (u > 0.0) & (u < 1.0)
        if not np.any(valid):
            continue
        # Asymmetric beta-like pulse (skew=1.0 -> symmetric raised cosine-like, <1 -> fast front edge)
        p_exp = 1.2 * skew
        q_exp = 1.6 / skew
        raw_shape = np.zeros_like(u)
        uv = u[valid]
        raw_shape[valid] = (uv ** p_exp) * ((1.0 - uv) ** q_exp)
        norm = np.sum(raw_shape) * dt_sub
        if norm > 1e-12:
            d[i0:i1] += area * (raw_shape / norm)
    return d


# =============================================================================
# 3. Empirical Calibration & Step-1 Validation against Real Q25 & Q14 Logs
# =============================================================================
def load_robot_csv(path: str) -> Dict[str, np.ndarray]:
    with open(path, "r", newline="") as f:
        rows = list(csv.DictReader(f))
    return {
        "t": np.array([float(r["t_s"]) for r in rows]),
        "V": np.array([float(r["battery_min_raw"]) for r in rows]),
        "tgt": np.array([float(r["shooter_tgt"]) for r in rows]),
        "rpm": np.array([float(r["shooter_rpm"]) for r in rows]),
        "raw": np.array([float(r["shooter_rpm_raw"]) for r in rows]),
        "pow": np.array([float(r["shooter_pow"]) for r in rows]),
        "js": np.array([int(r["just_shot"]) for r in rows]),
    }


def _replay_burst_exact_fsa(
    full: Dict[str, np.ndarray],
    t_start: float,
    t_end: float,
    pulses: List[Tuple[float, float, float]],
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    idx = np.where((full["t"] >= t_start) & (full["t"] <= t_end))[0]
    i0 = int(idx[0])
    dt_sub = 0.001
    t0 = float(full["t"][i0])
    t1 = float(full["t"][idx[-1]])
    n_sub = int(round((t1 - t0) / dt_sub)) + 2
    delay_steps = int(round(NOM_L_PLANT / dt_sub))

    # Pre-fill continuous delay pipeline from logged robot commands prior to t0
    p_buf = np.zeros(n_sub + delay_steps + 5, dtype=np.float64)
    for k in range(delay_steps):
        tk = t0 - (delay_steps - k) * dt_sub
        j = max(0, int(np.searchsorted(full["t"], tk, side="right")) - 1)
        p_buf[k] = full["pow"][j]

    # Pre-fill Shooter.java FSA history ring buffer from logged commands prior to i0
    hist_u, hist_p, hist_dt = [], [], []
    for j in range(max(1, i0 - 12), i0):
        dtj = min(0.1, max(0.0, float(full["t"][j] - full["t"][j - 1])))
        vc = min(NOM_V_MAX, max(NOM_V_MIN, float(full["V"][j])))
        hist_u.append(float(full["pow"][j]) * vc / NOM_V_NOM)
        hist_p.append(float(full["pow"][j]))
        hist_dt.append(dtj)

    # Disturbance array at 1 ms
    ts_grid = t0 + np.arange(n_sub + 5) * dt_sub
    d_arr = np.zeros(n_sub + 5, dtype=np.float64)
    for (t_on, dur, area) in pulses:
        mask = (ts_grid >= t_on) & (ts_grid <= t_on + dur)
        phase = (ts_grid[mask] - t_on) / dur
        d_arr[mask] += area * (1.0 - np.cos(2.0 * math.pi * phase)) / dur

    w = float(full["raw"][i0])
    rpm_f = float(full["rpm"][i0])
    integ = 0.0
    integ_tgt = float(full["tgt"][i0])
    p_cmd = float(full["pow"][i0 - 1])

    sim_rpm = np.zeros(len(idx))
    sim_raw = np.zeros(len(idx))
    sim_pow = np.zeros(len(idx))
    cur_sub = 0

    for m, gi in enumerate(idx):
        target_sub = int(round((float(full["t"][gi]) - t0) / dt_sub))
        V_now = float(full["V"][gi])
        while cur_sub < target_sub:
            p_buf[cur_sub + delay_steps] = p_cmd
            p_del = p_buf[cur_sub]
            if p_del <= 1e-4:
                dw = -w / NOM_TAU_COAST - d_arr[cur_sub]
            else:
                u12 = p_del * V_now / NOM_V_NOM
                dw = NOM_B0 * (u12 - (NOM_KS + NOM_KV * w)) - d_arr[cur_sub]
            w = max(0.0, w + dw * dt_sub)
            cur_sub += 1

        dt = min(0.1, max(0.0, float(full["t"][gi] - full["t"][gi - 1])))
        raw = w
        if m == 0:
            rpm_f = float(full["rpm"][gi])
        else:
            rpm_f += (dt / (NOM_TAU_F + dt)) * (raw - rpm_f)

        tgt = float(full["tgt"][gi])
        if tgt > 0.0:
            if abs(tgt - integ_tgt) > NOM_IRESET:
                integ = 0.0
            integ_tgt = tgt
            vComp = min(NOM_V_MAX, max(NOM_V_MIN, V_now))
            iTerm = NOM_KI * integ
            distU = iTerm * vComp / NOM_V_NOM
            horizon = NOM_L_CTRL + NOM_TAU_F
            span = 0.0
            used = 0
            for k in range(1, len(hist_dt) + 1):
                span += hist_dt[-k]
                used = k
                if span >= horizon:
                    break
            excess = max(0.0, span - horizon)
            wPred = rpm_f
            for k in range(used, 0, -1):
                sdt = max(0.0, hist_dt[-k] - excess) if k == used else hist_dt[-k]
                if sdt <= 0.0:
                    continue
                if hist_p[-k] <= 1e-4:
                    dw = -wPred / NOM_TAU_COAST
                else:
                    dw = NOM_B0 * (hist_u[-k] - (NOM_KS + NOM_KV * wPred + distU))
                wPred = max(0.0, wPred + dw * sdt)
            err = tgt - wPred
            measErr = tgt - rpm_f
            ff = (NOM_KS + NOM_KV * tgt) * (NOM_V_NOM / vComp)
            out = min(1.0, max(0.0, ff + NOM_KP * err + NOM_KQ * err * abs(err) + iTerm))
            if (
                abs(measErr) < NOM_IZONE
                and not (out >= 1.0 and measErr > 0.0)
                and not (out <= 0.0 and measErr < 0.0)
            ):
                integ = max(-0.10 / NOM_KI, min(0.10 / NOM_KI, integ + measErr * dt))
            hist_u.append(out * vComp / NOM_V_NOM)
            hist_p.append(out)
            hist_dt.append(dt)
            if len(hist_u) > 64:
                hist_u.pop(0)
                hist_p.pop(0)
                hist_dt.pop(0)
        else:
            out = 0.0
        p_cmd = out
        sim_rpm[m] = rpm_f
        sim_raw[m] = raw
        sim_pow[m] = out
    return idx, sim_rpm, sim_raw, sim_pow


def run_step1_validation() -> Tuple[Dict, List[Tuple[float, float]]]:
    """
    Validate continuous-time plant + exact Shooter.java (FSA_QUAD25) on Q25 Oto Burst 1
    and Q14 Oto Burst 1, and extract empirical ball-pulse library (duration_s, area_rpm).
    """
    validation_results = {}
    empirical_pulses: List[Tuple[float, float]] = []

    specs = [
        ("Q25_Oto_Burst1", Q25_OTO_CSV, 1.84, 2.80),
        ("Q14_Oto_Burst1", Q14_OTO_CSV, 1.70, 2.60),
        ("Q20_Oto_Burst1", Q20_OTO_CSV, 1.55, 2.75),
    ]
    for name, path, t0, t1 in specs:
        if not os.path.exists(path):
            continue
        full = load_robot_csv(path)
        idx = np.where((full["t"] >= t0) & (full["t"] <= t1))[0]
        js_times = full["t"][idx[full["js"][idx] == 1]]
        if len(js_times) == 0:
            continue
        x0, bounds = [], []
        for jt in js_times:
            x0.extend([float(jt) - 0.045, 0.080, 150.0])
            bounds.extend(
                [(float(jt) - 0.090, float(jt) + 0.005), (0.050, 0.105), (105.0, 230.0)]
            )

        def loss(x):
            ps = [(x[3 * k], x[3 * k + 1], x[3 * k + 2]) for k in range(len(js_times))]
            _, sr, sraw, sp = _replay_burst_exact_fsa(full, t0, t1, ps)
            return (
                float(np.mean((sr - full["rpm"][idx]) ** 2))
                + 0.25 * float(np.mean((sraw - full["raw"][idx]) ** 2))
                + 300.0 * float(np.mean((sp - full["pow"][idx]) ** 2))
            )

        res = minimize(loss, x0, method="Powell", bounds=bounds, options={"maxiter": 650})
        pulses = [
            (float(res.x[3 * k]), float(res.x[3 * k + 1]), float(res.x[3 * k + 2]))
            for k in range(len(js_times))
        ]
        _, sr, sraw, sp = _replay_burst_exact_fsa(full, t0, t1, pulses)
        for (_, dur, area) in pulses:
            empirical_pulses.append((dur, area))

        if name in ("Q25_Oto_Burst1", "Q14_Oto_Burst1"):
            validation_results[name] = {
                "n_samples": int(len(idx)),
                "n_shots": int(len(js_times)),
                "rpm_filt_mae": round(float(np.mean(np.abs(sr - full["rpm"][idx]))), 2),
                "rpm_raw_mae": round(float(np.mean(np.abs(sraw - full["raw"][idx]))), 2),
                "pow_mae": round(float(np.mean(np.abs(sp - full["pow"][idx]))), 4),
                "rpm_filt_corr": round(float(np.corrcoef(sr, full["rpm"][idx])[0, 1]), 4),
                "pow_corr": round(float(np.corrcoef(sp, full["pow"][idx])[0, 1]), 4),
                "fitted_pulses": [
                    {
                        "t_onset_s": round(p[0], 3),
                        "dur_ms": round(p[1] * 1000.0, 1),
                        "area_rpm": round(p[2], 1),
                    }
                    for p in pulses
                ],
            }

    if not empirical_pulses:
        sim_json = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim_results.json")
        if os.path.exists(sim_json):
            with open(sim_json, "r") as f:
                cached = json.load(f)
            validation_results = cached.get("step1_validation", {})
            for run in validation_results.values():
                for p in run.get("fitted_pulses", []):
                    empirical_pulses.append((p["dur_ms"] / 1000.0, p["area_rpm"]))
    if not empirical_pulses:
        empirical_pulses = [(0.078, 150.0)]
    return validation_results, empirical_pulses


def sample_ball_pulses(
    rng: np.random.Generator,
    empirical_pulses: List[Tuple[float, float]],
    t_first: float,
    spacing: float,
    n_balls: int = 4,
) -> List[Tuple[float, float, float, float]]:
    """
    Sample 4 realistic ball impact pulses from empirical Q14/Q20/Q25 pulse bank
    with realistic spread (~68-92 ms pulse, ~100-170 RPM raw drop, area ~125-195 RPM).
    """
    pulses = []
    t_cur = t_first
    for b in range(n_balls):
        base_dur, base_area = empirical_pulses[int(rng.integers(0, len(empirical_pulses)))]
        dur = float(np.clip(base_dur * rng.uniform(0.86, 1.06), 0.064, 0.095))
        # Realistic spread covering 100-170 RPM raw drops (since motor pushes during pulse,
        # area ~135-195 RPM produces ~100-168 RPM raw drop)
        area = float(np.clip(base_area * rng.uniform(0.84, 1.24), 120.0, 205.0))
        skew = float(rng.uniform(0.75, 1.15))
        pulses.append((t_cur, dur, area, skew))
        t_cur += spacing + float(rng.uniform(-0.008, 0.008))
    return pulses


# =============================================================================
# 4. Part A: Decoupled Shot / Disturbance Detectors (5 Algorithms)
# =============================================================================
class BaseDetector:
    name: str = "Base"

    def reset(self, init_rpm: float = 0.0):
        raise NotImplementedError

    def update(
        self,
        rpm_raw: float,
        rpm_filt: float,
        u_eff_del: float,
        p_del: float,
        target: float,
        feeding: bool,
        dt: float,
        dist_u: float = 0.0,
    ) -> Tuple[bool, float]:
        """Returns (just_detected, soft_prob_in_0_1)."""
        raise NotImplementedError


class DetShotDetector(BaseDetector):
    """Exact port of ShotDetector.java: peak_filt - rpm_filt > 50 + 0.3s linger."""

    name = "ShotDetector"

    def __init__(self, drop_rpm=50.0, recover_rpm=30.0, linger_sec=0.3):
        self.drop_rpm = drop_rpm
        self.recover_rpm = recover_rpm
        self.linger_sec = linger_sec
        self.reset()

    def reset(self, init_rpm: float = 0.0):
        self.armed = True
        self.peak = init_rpm
        self.min_rpm = init_rpm
        self.since_feed = 1e9

    def update(self, rpm_raw, rpm_filt, u_eff_del, p_del, target, feeding, dt, dist_u=0.0):
        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active = target > 0.0 and (feeding or self.since_feed < self.linger_sec)
        if not active:
            self.armed = True
            self.peak = rpm_filt
            return False, 0.0
        just_shot = False
        if self.armed:
            self.peak = max(self.peak, rpm_filt)
            if self.peak - rpm_filt > self.drop_rpm:
                self.armed = False
                self.min_rpm = rpm_filt
                just_shot = True
        else:
            self.min_rpm = min(self.min_rpm, rpm_filt)
            if (rpm_filt - self.min_rpm > self.recover_rpm) or (rpm_filt >= target - 20.0):
                self.armed = True
                self.peak = rpm_filt
        prob = min(1.0, max(0.0, (self.peak - rpm_filt) / self.drop_rpm)) if self.armed else 1.0
        return just_shot, prob


class DetPeakDropRaw(BaseDetector):
    """peak_raw - rpm_raw > 88 + 0.3s linger."""

    name = "PeakDrop_raw"

    def __init__(self, drop_rpm=88.0, recover_rpm=35.0, linger_sec=0.3):
        self.drop_rpm = drop_rpm
        self.recover_rpm = recover_rpm
        self.linger_sec = linger_sec
        self.reset()

    def reset(self, init_rpm: float = 0.0):
        self.armed = True
        self.peak = init_rpm
        self.min_rpm = init_rpm
        self.since_feed = 1e9

    def update(self, rpm_raw, rpm_filt, u_eff_del, p_del, target, feeding, dt, dist_u=0.0):
        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active = target > 0.0 and (feeding or self.since_feed < self.linger_sec)
        if not active:
            self.armed = True
            self.peak = rpm_raw
            return False, 0.0
        just_shot = False
        if self.armed:
            self.peak = max(self.peak, rpm_raw)
            if self.peak - rpm_raw > self.drop_rpm:
                self.armed = False
                self.min_rpm = rpm_raw
                just_shot = True
        else:
            self.min_rpm = min(self.min_rpm, rpm_raw)
            if (rpm_raw - self.min_rpm > self.recover_rpm) or (rpm_filt >= target - 20.0):
                self.armed = True
                self.peak = rpm_raw
        prob = min(1.0, max(0.0, (self.peak - rpm_raw) / self.drop_rpm)) if self.armed else 1.0
        return just_shot, prob


class DetHybrid(BaseDetector):
    """
    Hybrid: min(S_cum85, PeakDrop_raw) — progressive telescoping cumulative model innovation
    with RPM drop guard + raw peak-drop fallback.
    """

    name = "Hybrid"

    def __init__(
        self,
        s_thresh=85.0,
        raw_drop_thresh=88.0,
        drop_guard_filt=30.0,
        drift_rpm_s=320.0,
        linger_sec=0.3,
    ):
        self.s_thresh = s_thresh
        self.raw_drop_thresh = raw_drop_thresh
        self.drop_guard_filt = drop_guard_filt
        self.drift_rpm_s = drift_rpm_s
        self.linger_sec = linger_sec
        self.reset()

    def reset(self, init_rpm: float = 0.0):
        self.armed = True
        self.peak_raw = init_rpm
        self.peak_filt = init_rpm
        self.min_filt = init_rpm
        self.prev_raw = init_rpm
        self.prev_filt = init_rpm
        self.s_cum = 0.0
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_eff_del, p_del, target, feeding, dt, dist_u=0.0):
        if not self.initialized:
            self.prev_raw = rpm_raw
            self.prev_filt = rpm_filt
            self.peak_raw = rpm_raw
            self.peak_filt = rpm_filt
            self.initialized = True
        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Model-expected delta RPM over dt
        if p_del <= 1e-4:
            dw_mod = (-self.prev_filt / NOM_TAU_COAST) * dt
        else:
            dw_mod = NOM_B0 * (u_eff_del - (NOM_KS + NOM_KV * self.prev_filt + dist_u)) * dt
        # One-step innovation (positive when wheel dropped faster than model predicted)
        innov = (self.prev_raw + dw_mod) - rpm_raw
        # Guard against belt-slip positive-acceleration false buildup: only integrate
        # positive innovation when filtered RPM isn't strongly rising
        if rpm_filt > self.prev_filt + 4.0:
            self.s_cum = max(0.0, self.s_cum - 30.0)
        else:
            self.s_cum = max(0.0, self.s_cum + innov - self.drift_rpm_s * dt)

        self.prev_raw = rpm_raw
        self.prev_filt = rpm_filt

        if not active:
            self.armed = True
            self.peak_raw = rpm_raw
            self.peak_filt = rpm_filt
            self.s_cum = 0.0
            return False, 0.0

        just_shot = False
        if self.armed:
            self.peak_raw = max(self.peak_raw, rpm_raw)
            self.peak_filt = max(self.peak_filt, rpm_filt)
            drop_raw = self.peak_raw - rpm_raw
            drop_filt = self.peak_filt - rpm_filt
            trig_scum = (self.s_cum >= self.s_thresh) and (drop_filt >= self.drop_guard_filt)
            trig_peak = drop_raw > self.raw_drop_thresh
            if trig_scum or trig_peak:
                self.armed = False
                self.min_filt = rpm_filt
                self.s_cum = 0.0
                just_shot = True
        else:
            self.min_filt = min(self.min_filt, rpm_filt)
            if (rpm_filt - self.min_filt > 26.0) or (rpm_filt >= target - 20.0):
                self.armed = True
                self.peak_raw = rpm_raw
                self.peak_filt = rpm_filt
                self.s_cum = 0.0
        prob = min(1.0, self.s_cum / self.s_thresh) if self.armed else 1.0
        return just_shot, prob


class DetSPRTDrop(BaseDetector):
    """
    Wald Sequential Probability Ratio Test (CUSUM-SPRT) on model innovation + drop guard.
    Tests H1 (ball impact d_ball=1850 RPM/s) vs H0 (free wheel) progressively.
    """

    name = "SPRT_Drop"

    def __init__(
        self,
        d_ball_h1=1850.0,
        sigma_innov=24.0,
        a_thresh=5.5,
        drop_guard_filt=24.0,
        linger_sec=0.3,
    ):
        self.d_ball_h1 = d_ball_h1
        self.sigma_innov = sigma_innov
        self.a_thresh = a_thresh
        self.drop_guard_filt = drop_guard_filt
        self.linger_sec = linger_sec
        self.reset()

    def reset(self, init_rpm: float = 0.0):
        self.armed = True
        self.peak_filt = init_rpm
        self.min_filt = init_rpm
        self.prev_raw = init_rpm
        self.prev_filt = init_rpm
        self.llr = 0.0
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_eff_del, p_del, target, feeding, dt, dist_u=0.0):
        if not self.initialized:
            self.prev_raw = rpm_raw
            self.prev_filt = rpm_filt
            self.peak_filt = rpm_filt
            self.initialized = True
        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        if p_del <= 1e-4:
            dw_mod = (-self.prev_filt / NOM_TAU_COAST) * dt
        else:
            dw_mod = NOM_B0 * (u_eff_del - (NOM_KS + NOM_KV * self.prev_filt + dist_u)) * dt
        innov = (self.prev_raw + dw_mod) - rpm_raw
        mu1 = self.d_ball_h1 * max(dt, 0.005)
        var = self.sigma_innov ** 2
        # Wald LLR increment with slight damping when RPM is rising (protects belt-slip accel)
        step_llr = (mu1 / var) * (innov - 0.5 * mu1)
        if rpm_filt > self.prev_filt + 4.0:
            self.llr = max(0.0, self.llr - 2.0)
        else:
            self.llr = max(0.0, min(self.a_thresh * 2.0, self.llr + step_llr))

        self.prev_raw = rpm_raw
        self.prev_filt = rpm_filt

        if not active:
            self.armed = True
            self.peak_filt = rpm_filt
            self.llr = 0.0
            return False, 0.0

        just_shot = False
        if self.armed:
            self.peak_filt = max(self.peak_filt, rpm_filt)
            drop_filt = self.peak_filt - rpm_filt
            if self.llr >= self.a_thresh and drop_filt >= self.drop_guard_filt:
                self.armed = False
                self.min_filt = rpm_filt
                self.llr = 0.0
                just_shot = True
        else:
            self.min_filt = min(self.min_filt, rpm_filt)
            if (rpm_filt - self.min_filt > 26.0) or (rpm_filt >= target - 20.0):
                self.armed = True
                self.peak_filt = rpm_filt
                self.llr = 0.0
        prob = 1.0 / (1.0 + math.exp(-max(-10.0, min(10.0, self.llr - 0.5 * self.a_thresh))))
        return just_shot, prob


class DetIMM2Bayes(BaseDetector):
    """
    2-Mode Interacting Multiple Model (IMM) Bayesian Filter:
      Mode 0: Free wheel  dw/dt = b0*(u_del - (kS + kV*w + distU))
      Mode 1: Ball load   dw/dt = b0*(u_del - (kS + kV*w + distU)) - d_ball
    Maintains smooth posterior probability p_k = P(Mode 1 | y_{1:k}) in [0, 1].
    Includes continuous-time Markov transitions (auto-cancels within 1-2 frames if noise clears)
    and a lightweight causal online calm noise-floor estimator so 2x/3x noise self-calibrates.
    """

    name = "IMM2_Bayes"

    def __init__(
        self,
        d_ball_nom=1950.0,
        lam_01=1.8,      # entry rate 0 -> 1 [1/s]
        lam_10=10.5,     # exit rate 1 -> 0 [1/s] (~95 ms mean persistence)
        q0_std=160.0,    # free-wheel process accel std [RPM/s]
        q1_std=620.0,    # ball-load process accel std [RPM/s] (covers 100-170 RPM spread)
        r_nom_std=15.0,  # nominal measurement noise std [RPM]
        confirm_thresh=0.90,
        rearm_thresh=0.25,
        linger_sec=0.3,
    ):
        self.d_ball_nom = d_ball_nom
        self.lam_01 = lam_01
        self.lam_10 = lam_10
        self.q0_std = q0_std
        self.q1_std = q1_std
        self.r_nom_std = r_nom_std
        self.confirm_thresh = confirm_thresh
        self.rearm_thresh = rearm_thresh
        self.linger_sec = linger_sec
        self.reset()

    def reset(self, init_rpm: float = 0.0):
        self.mu = [0.98, 0.02]  # [P(M0), P(M1)]
        self.x = [init_rpm, init_rpm]
        self.P = [225.0, 225.0]
        self.armed = True
        self.since_feed = 1e9
        self.initialized = False
        self.r_est_var = self.r_nom_std ** 2
        self.prev_filt = init_rpm

    def update(self, rpm_raw, rpm_filt, u_eff_del, p_del, target, feeding, dt, dist_u=0.0):
        if not self.initialized or dt <= 0.0:
            self.x = [rpm_raw, rpm_raw]
            self.P = [225.0, 225.0]
            self.mu = [0.98, 0.02]
            self.prev_filt = rpm_filt
            self.initialized = True
            return False, 0.0

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Continuous-time Markov transition matrix Pi(dt)
        p01 = 1.0 - math.exp(-self.lam_01 * dt)
        p10 = 1.0 - math.exp(-self.lam_10 * dt)
        Pi = ((1.0 - p01, p01), (p10, 1.0 - p10))

        # 1. IMM Mixing step
        c = [
            max(1e-12, Pi[0][0] * self.mu[0] + Pi[1][0] * self.mu[1]),
            max(1e-12, Pi[0][1] * self.mu[0] + Pi[1][1] * self.mu[1]),
        ]

        x0_mix = [0.0, 0.0]
        P0_mix = [0.0, 0.0]
        for j in (0, 1):
            w0j = Pi[0][j] * self.mu[0] / c[j]
            w1j = Pi[1][j] * self.mu[1] / c[j]
            xm = w0j * self.x[0] + w1j * self.x[1]
            dx0 = self.x[0] - xm
            dx1 = self.x[1] - xm
            pm = w0j * (self.P[0] + dx0 * dx0) + w1j * (self.P[1] + dx1 * dx1)
            x0_mix[j] = xm
            P0_mix[j] = pm

        # 2. Mode-matched Kalman prediction & likelihood
        R_use = max(self.r_nom_std ** 2, self.r_est_var)
        log_lik = [0.0, 0.0]
        x_upd = [0.0, 0.0]
        P_upd = [0.0, 0.0]
        innov0 = 0.0
        S0 = R_use

        for j in (0, 1):
            xm = x0_mix[j]
            if p_del <= 1e-4:
                a_mot = -xm / NOM_TAU_COAST
                F = max(0.5, 1.0 - dt / NOM_TAU_COAST)
            else:
                a_mot = NOM_B0 * (u_eff_del - (NOM_KS + NOM_KV * xm + dist_u))
                F = max(0.5, 1.0 - NOM_B0 * NOM_KV * dt)
            d_load = self.d_ball_nom if j == 1 else 0.0
            xp = max(0.0, xm + (a_mot - d_load) * dt)
            q_std = self.q1_std if j == 1 else self.q0_std
            Q = (q_std * dt) ** 2 + 16.0
            Pp = F * F * P0_mix[j] + Q
            innov = rpm_raw - xp
            S = Pp + R_use
            if j == 0:
                innov0 = innov
                S0 = S
            # Huber-capped Gaussian log-likelihood (5-sigma cap resists single-frame glitches)
            z2 = min(25.0, (innov * innov) / S)
            log_lik[j] = -0.5 * math.log(S) - 0.5 * z2
            K = Pp / S
            x_upd[j] = max(0.0, xp + K * innov)
            P_upd[j] = max(1.0, (1.0 - K) * Pp)

        # 3. Mode probability update
        m_max = max(log_lik[0] + math.log(c[0]), log_lik[1] + math.log(c[1]))
        l0 = math.exp((log_lik[0] + math.log(c[0])) - m_max)
        l1 = math.exp((log_lik[1] + math.log(c[1])) - m_max)
        tot = l0 + l1
        self.mu = [l0 / tot, l1 / tot]
        self.x = x_upd
        self.P = P_upd
        p_k = self.mu[1]

        # Causal online calm noise-variance tracker (only updates when clearly calm or rising)
        if p_k < 0.25 or innov0 > 0.0:
            est_r = max(self.r_nom_std ** 2, min(55.0 ** 2, innov0 * innov0 - max(0.0, S0 - R_use)))
            alpha_r = 1.0 - math.exp(-dt / 1.0)
            self.r_est_var += alpha_r * (est_r - self.r_est_var)

        self.prev_filt = rpm_filt

        if not active:
            self.armed = True
            return False, p_k

        # Discrete shot confirmation (hysteresis on p_k > 0.90, re-arm < 0.25)
        just_shot = False
        if self.armed:
            if p_k > self.confirm_thresh:
                self.armed = False
                just_shot = True
        else:
            if p_k < self.rearm_thresh:
                self.armed = True
        return just_shot, p_k


# =============================================================================
# 5. Part B: Control / Post-Detection Recovery Architectures (8 Controllers)
# =============================================================================
class BaseController:
    name: str = "Base"

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        raise NotImplementedError

    def step(
        self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float
    ) -> Tuple[float, Dict[str, float]]:
        """Returns (power_cmd, telemetry_dict)."""
        raise NotImplementedError


class FSABaseController(BaseController):
    """Exact Shooter.java (FSA_QUAD25) base class with clean hooks for Part B variants."""

    name = "Baseline_FSA"

    def __init__(self):
        self.kS = NOM_KS
        self.kV = NOM_KV
        self.kP = NOM_KP
        self.kI = NOM_KI
        self.kQ = NOM_KQ
        self.L_ctrl = NOM_L_CTRL
        self.b0 = NOM_B0
        self.tau_f = NOM_TAU_F
        self.tau_coast = NOM_TAU_COAST
        self.iZone = NOM_IZONE
        self.iReset = NOM_IRESET
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        self.rpm_f = init_rpm
        self.prev_rpm_f = init_rpm
        self.integ = 0.0
        self.integ_tgt = init_rpm if init_rpm > 0 else None
        self.hist_u: List[float] = []
        self.hist_p: List[float] = []
        self.hist_dt: List[float] = []
        # Separate un-cleared pipeline buffer strictly for plant-delay lookup by observers/detectors
        self.obs_u: List[float] = []
        self.obs_p: List[float] = []
        self.obs_dt: List[float] = []
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, init_v))
        u_eq = self.kS + self.kV * init_rpm
        p_eq = min(1.0, max(0.0, u_eq * NOM_V_NOM / vComp))
        for _ in range(8):
            self.hist_u.append(p_eq * vComp / NOM_V_NOM)
            self.hist_p.append(p_eq)
            self.hist_dt.append(0.024)
            self.obs_u.append(p_eq * vComp / NOM_V_NOM)
            self.obs_p.append(p_eq)
            self.obs_dt.append(0.024)
        self.initialized = True

    def _get_delayed_cmd(self, delay_sec: float = NOM_L_PLANT) -> Tuple[float, float]:
        """Look up applied (u_eff, p) from `delay_sec` ago in causal command buffer."""
        if not self.obs_dt:
            return 0.0, 0.0
        span = 0.0
        for k in range(1, len(self.obs_dt) + 1):
            span += self.obs_dt[-k]
            if span >= delay_sec:
                return self.obs_u[-k], self.obs_p[-k]
        return self.obs_u[0], self.obs_p[0]

    def _push_obs(self, u_eff: float, p_out: float, dt: float):
        self.obs_u.append(u_eff)
        self.obs_p.append(p_out)
        self.obs_dt.append(dt)
        if len(self.obs_u) > 64:
            self.obs_u.pop(0)
            self.obs_p.pop(0)
            self.obs_dt.pop(0)

    def _push_hist(self, u_eff: float, p_out: float, dt: float):
        self.hist_u.append(u_eff)
        self.hist_p.append(p_out)
        self.hist_dt.append(dt)
        if len(self.hist_u) > 64:
            self.hist_u.pop(0)
            self.hist_p.pop(0)
            self.hist_dt.pop(0)

    def _predict_rpm(
        self,
        measured_rpm: float,
        dist_u: float,
        excess_scale: float = 1.0,
        clamp_u_eq: bool = False,
        extra_accel_fn=None,
        horizon_override: Optional[float] = None,
    ) -> float:
        if self.L_ctrl <= 0.0 or self.b0 <= 0.0 or not self.hist_dt:
            return measured_rpm
        horizon = (
            horizon_override
            if horizon_override is not None
            else (self.L_ctrl + (self.tau_f if self.tau_f > 0.0 else 0.0))
        )
        span = 0.0
        used = 0
        for k in range(1, len(self.hist_dt) + 1):
            span += self.hist_dt[-k]
            used = k
            if span >= horizon:
                break
        excess = max(0.0, span - horizon)
        wPred = measured_rpm
        t_ahead = 0.0
        for k in range(used, 0, -1):
            sdt = max(0.0, self.hist_dt[-k] - excess) if k == used else self.hist_dt[-k]
            if sdt <= 0.0:
                continue
            if self.hist_p[-k] <= 1e-4:
                dw = -wPred / self.tau_coast
            else:
                u_eq = self.kS + self.kV * wPred + dist_u
                u_val = self.hist_u[-k]
                if clamp_u_eq and u_val > u_eq:
                    u_val = u_eq
                elif excess_scale < 1.0 and u_val > u_eq:
                    u_val = u_eq + excess_scale * (u_val - u_eq)
                dw = self.b0 * (u_val - u_eq)
            if extra_accel_fn is not None:
                dw += extra_accel_fn(t_ahead)
            wPred = max(0.0, wPred + dw * sdt)
            t_ahead += sdt
        return wPred

    def _update_lpf(self, rpm_raw: float, dt: float):
        self.prev_rpm_f = self.rpm_f
        if self.tau_f > 0.0:
            if dt <= 0.0 or dt >= 0.1:
                self.rpm_f = rpm_raw
            else:
                self.rpm_f += (dt / (self.tau_f + dt)) * (rpm_raw - self.rpm_f)
        else:
            self.rpm_f = rpm_raw

    def _compute_quad_pi(self, wPred: float, target: float, v_meas: float, dt: float) -> Tuple[float, float]:
        if self.integ_tgt is None or abs(target - self.integ_tgt) > self.iReset:
            self.integ = 0.0
        self.integ_tgt = target
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        iTerm = self.kI * self.integ
        err = target - wPred
        measErr = target - self.rpm_f
        ff = (self.kS + self.kV * target) * (NOM_V_NOM / vComp)
        quad = self.kQ * err * abs(err) if self.kQ > 0.0 else 0.0
        out = min(1.0, max(0.0, ff + self.kP * err + quad + iTerm))
        if (
            self.kI != 0.0
            and abs(measErr) < self.iZone
            and not (out >= 1.0 and measErr > 0.0)
            and not (out <= 0.0 and measErr < 0.0)
        ):
            self.integ = max(-0.10 / abs(self.kI), min(0.10 / abs(self.kI), self.integ + measErr * dt))
        return out, vComp

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        wPred = self._predict_rpm(self.rpm_f, distU)
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": 0.0}


class CtrlIMM2SoftFSA(FSABaseController):
    """
    IMM2_SoftFSA: IMM2_Bayes continuous certainty p_k smoothly scales FSA excess histU
    by (1 - p_k) — absorbing ball-dissipated pipeline energy continuously with zero if/else
    cliff, auto-cancelling immediately if noise clears!
    """

    name = "IMM2_SoftFSA"

    def __init__(self):
        self.imm = DetIMM2Bayes()
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.imm.reset(init_rpm)

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_k = self.imm.update(rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt, distU)
        # Excess motor torque in the dead-time pipeline is physically absorbed by the ball
        # proportional to p_k; attenuate stored excess at rate p_k / 55 ms and scale new push
        # by (1 - p_k). When p_k -> 0 on ball exit, old ball-spent commands stay attenuated
        # while fresh recovery commands enter at 100% strength to prevent overshoot!
        u_eq_now = self.kS + self.kV * self.rpm_f + distU
        if p_k > 0.05 and self.hist_u:
            decay = max(0.0, 1.0 - p_k * min(1.0, dt / 0.055))
            for k in range(len(self.hist_u)):
                if self.hist_u[k] > u_eq_now:
                    self.hist_u[k] = u_eq_now + decay * (self.hist_u[k] - u_eq_now)
        wPred = self._predict_rpm(self.rpm_f, distU, excess_scale=(1.0 - 0.65 * p_k))
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        u_hist = (
            u_eq_now + (1.0 - p_k) * (u_eff - u_eq_now)
            if u_eff > u_eq_now
            else u_eff
        )
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": p_k}


class CtrlFixB1ClampFSA(FSABaseController):
    """FixB1_ClampFSA: continuous histU <= u_eq clamp when rpm < prev - 4 && rpm < tgt - 15."""

    name = "FixB1_ClampFSA"

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        dropping = (self.rpm_f < self.prev_rpm_f - 4.0) and (self.rpm_f < target - 15.0)
        wPred = self._predict_rpm(self.rpm_f, distU, clamp_u_eq=dropping)
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": 1.0 if dropping else 0.0}


class CtrlEventFSA(FSABaseController):
    """Generic Event-Driven FSA: on detector confirm -> hist.clear() + brief recovery window."""

    def __init__(self, name: str, detector: BaseDetector, recovery_sec: float = 0.065):
        self.name = name
        self.det = detector
        self.recovery_sec = recovery_sec
        self.rec_timer = 0.0
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.det.reset(init_rpm)
        self.rec_timer = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        just_det, prob = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt, distU
        )
        if just_det:
            self.hist_u.clear()
            self.hist_p.clear()
            self.hist_dt.clear()
            self.rec_timer = self.recovery_sec

        in_rec = False
        if self.rec_timer > 0.0:
            self.rec_timer = max(0.0, self.rec_timer - dt)
            # While recovering below target - 25 RPM, clamp excess histU so we don't dip early
            if self.rpm_f < target - 25.0:
                in_rec = True
            else:
                self.rec_timer = 0.0

        wPred = self._predict_rpm(self.rpm_f, distU, clamp_u_eq=in_rec)
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        u_eq_now = self.kS + self.kV * self.rpm_f + distU
        # During brief ball-passage recovery window, do not push ball-absorbed excess into FSA hist
        u_hist = min(u_eff, u_eq_now) if in_rec else u_eff
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": 1.0 if in_rec else 0.0}


class CtrlDelayedESOFSA(FSABaseController):
    """
    DelayedESO_FSA: Linear Extended State Observer (z1=w, z2=disturbance accel)
    driven by delayed u_eff(t - L_plant) and fed into FSA prediction.
    """

    name = "DelayedESO_FSA"

    def __init__(self, omega_o: float = 15.0, z2_decay_tau: float = 0.075):
        self.omega_o = omega_o
        self.z2_decay_tau = z2_decay_tau
        self.z1 = TARGET_RPM
        self.z2 = 0.0
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.z1 = init_rpm
        self.z2 = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        # Sub-stepped ESO for unconditional stability under dt=42ms jitter
        n_sub = 4
        h = dt / n_sub
        b1 = 2.0 * self.omega_o
        b2 = self.omega_o * self.omega_o
        for _ in range(n_sub):
            e_obs = rpm_raw - self.z1
            if p_del <= 1e-4:
                a_mot = -self.z1 / self.tau_coast
            else:
                a_mot = self.b0 * (u_del - (self.kS + self.kV * self.z1))
            dz1 = a_mot + self.z2 + b1 * e_obs
            dz2 = b2 * e_obs
            self.z1 = max(0.0, self.z1 + dz1 * h)
            self.z2 = max(-3800.0, min(1800.0, self.z2 + dz2 * h))

        # Feed ESO disturbance estimate z2 into FSA prediction (distU=0 to avoid double-counting)
        z2_now = self.z2
        tau_d = self.z2_decay_tau
        wPred = self._predict_rpm(
            self.rpm_f,
            dist_u=0.0,
            extra_accel_fn=lambda t_ahead: z2_now * math.exp(-t_ahead / tau_d),
        )
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": min(1.0, max(0.0, -z2_now / 2000.0))}


class CtrlAdaptiveQKalmanFSA(FSABaseController):
    """
    AdaptiveQ_KalmanFSA: 2-state [w, d] Kalman filter with innovation-driven (NIS)
    adaptive process noise Q_d, feeding state & disturbance estimate into FSA.
    """

    name = "AdaptiveQ_KalmanFSA"

    def __init__(self):
        self.w_hat = TARGET_RPM
        self.d_hat = 0.0
        self.P = np.diag([100.0, 200.0 ** 2])
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.w_hat = init_rpm
        self.d_hat = 0.0
        self.P = np.diag([100.0, 200.0 ** 2])

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)

        # 1. State prediction
        phi_d = math.exp(-dt / 0.14)
        if p_del <= 1e-4:
            a_mot = -self.w_hat / self.tau_coast
            f00 = max(0.5, 1.0 - dt / self.tau_coast)
        else:
            a_mot = self.b0 * (u_del - (self.kS + self.kV * self.w_hat))
            f00 = max(0.5, 1.0 - self.b0 * self.kV * dt)
        w_pred = max(0.0, self.w_hat + (a_mot + self.d_hat) * dt)
        d_pred = phi_d * self.d_hat

        F = np.array([[f00, dt], [0.0, phi_d]], dtype=np.float64)
        R_nom = 14.5 ** 2

        # Base Q to compute NIS
        q_w_base = (80.0 * dt) ** 2 + 4.0
        q_d_base = (240.0 ** 2) * dt / 0.024
        P_base = F @ self.P @ F.T + np.array([[q_w_base, 0.0], [0.0, q_d_base]])
        innov = rpm_raw - w_pred
        S_base = P_base[0, 0] + R_nom
        nis = (innov * innov) / max(1.0, S_base)

        # Innovation-driven Adaptive Q scaling
        q_scale = min(90.0, 1.0 + 4.5 * max(0.0, nis - 2.2))
        Q_adapt = np.array([[q_w_base, 0.0], [0.0, q_d_base * q_scale]], dtype=np.float64)
        P_pred = F @ self.P @ F.T + Q_adapt

        S = P_pred[0, 0] + R_nom
        K0 = P_pred[0, 0] / S
        K1 = P_pred[1, 0] / S
        self.w_hat = max(0.0, w_pred + K0 * innov)
        self.d_hat = max(-3800.0, min(1800.0, d_pred + K1 * innov))

        # Joseph-like covariance update
        I_KH = np.array([[1.0 - K0, 0.0], [-K1, 1.0]])
        self.P = I_KH @ P_pred
        self.P = 0.5 * (self.P + self.P.T)
        self.P[0, 0] = max(1.0, self.P[0, 0])
        self.P[1, 1] = max(100.0, min(4000.0 ** 2, self.P[1, 1]))

        # Predict forward from w_hat using horizon L_ctrl + 12ms (KF effective lag)
        d_now = self.d_hat
        wPred = self._predict_rpm(
            self.w_hat,
            dist_u=0.0,
            extra_accel_fn=lambda t_ahead: d_now * math.exp(-t_ahead / 0.09),
            horizon_override=self.L_ctrl + 0.012,
        )
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_k": min(1.0, max(0.0, -d_now / 2000.0))}


class CtrlClassicalSIMCPI(FSABaseController):
    """Classical SIMC / Tyreus-Luyben PI (no dead-time predictor, kQ=0, exact tuner gains)."""

    name = "Classical_SIMC_PI"

    def __init__(self):
        super().__init__()
        self.kP = 0.001234
        self.kI = 0.001258
        self.kQ = 0.0
        self.L_ctrl = 0.0
        self.iZone = 60.0
        self.reset()


def make_controllers() -> List[BaseController]:
    return [
        FSABaseController(),
        CtrlIMM2SoftFSA(),
        CtrlFixB1ClampFSA(),
        CtrlEventFSA("Hybrid_EventFSA", DetHybrid(), recovery_sec=0.065),
        CtrlEventFSA("LateShotDet_EventFSA", DetShotDetector(), recovery_sec=0.065),
        CtrlDelayedESOFSA(),
        CtrlAdaptiveQKalmanFSA(),
        CtrlClassicalSIMCPI(),
    ]


def make_detectors() -> List[BaseDetector]:
    return [
        DetShotDetector(),
        DetPeakDropRaw(),
        DetHybrid(),
        DetSPRTDrop(),
        DetIMM2Bayes(),
    ]


# =============================================================================
# 6. Core Closed-Loop Simulation Runner (1 ms continuous plant)
# =============================================================================
def run_episode(
    ctrl: BaseController,
    cfg: ScenarioConfig,
    ts_loop: np.ndarray,
    noise_loop: np.ndarray,
    v_true_sub: np.ndarray,
    v_meas_loop: np.ndarray,
    d_ball_sub: np.ndarray,
    feeding_loop: np.ndarray,
    target: float = TARGET_RPM,
    record_trace: bool = False,
) -> Dict:
    dt_sub = 0.001
    n_sub = len(v_true_sub)
    delay_steps = int(round(cfg.l_plant / dt_sub))
    b0_act = NOM_B0 * cfg.b0_scale

    # Steady-state initial power at t=0
    v0 = float(v_true_sub[0])
    u_eq0 = NOM_KS + NOM_KV * target
    p_init = min(1.0, max(0.0, u_eq0 * NOM_V_NOM / v0))

    p_buf = np.full(n_sub + delay_steps + 5, p_init, dtype=np.float64)
    w = target
    p_cmd = p_init
    ctrl.reset(init_rpm=target, init_v=float(v_meas_loop[0]))

    m_loops = len(ts_loop)
    w_true_loop = np.zeros(m_loops, dtype=np.float64)
    rpm_raw_loop = np.zeros(m_loops, dtype=np.float64)
    rpm_filt_loop = np.zeros(m_loops, dtype=np.float64)
    pow_loop = np.zeros(m_loops, dtype=np.float64)
    u_del_loop = np.zeros(m_loops, dtype=np.float64)
    p_del_loop = np.zeros(m_loops, dtype=np.float64)
    pk_loop = np.zeros(m_loops, dtype=np.float64)
    w_true_sub = np.zeros(n_sub, dtype=np.float64) if record_trace else None

    # Local bindings for fast 1 ms inner loop
    kS = NOM_KS
    kV = NOM_KV
    tau_c_inv = 1.0 / NOM_TAU_COAST
    inv_12 = 1.0 / NOM_V_NOM

    cur_sub = 0
    max_w_sub = target
    w_at_sub = np.zeros(n_sub, dtype=np.float64)

    for i in range(m_loops):
        t_i = float(ts_loop[i])
        target_sub = min(n_sub - 1, int(round(t_i * 1000.0)))
        while cur_sub < target_sub:
            p_buf[cur_sub + delay_steps] = p_cmd
            p_del = p_buf[cur_sub]
            if p_del <= 1e-4:
                dw = -w * tau_c_inv - d_ball_sub[cur_sub]
            else:
                u12 = p_del * v_true_sub[cur_sub] * inv_12
                dw = b0_act * (u12 - (kS + kV * w)) - d_ball_sub[cur_sub]
            w += dw * dt_sub
            if w < 0.0:
                w = 0.0
            w_at_sub[cur_sub] = w
            if w > max_w_sub:
                max_w_sub = w
            cur_sub += 1
        w_at_sub[cur_sub] = w

        dt = float(ts_loop[i] - ts_loop[i - 1]) if i > 0 else cfg.dt_mean
        raw = max(0.0, w + float(noise_loop[i]))
        out, info = ctrl.step(raw, float(v_meas_loop[i]), target, bool(feeding_loop[i]), dt)
        p_cmd = out

        w_true_loop[i] = w
        rpm_raw_loop[i] = raw
        rpm_filt_loop[i] = info["rpm_f"]
        pow_loop[i] = out
        pk_loop[i] = info.get("p_k", 0.0)
        u_d, p_d = ctrl._get_delayed_cmd(NOM_L_PLANT)
        u_del_loop[i] = u_d
        p_del_loop[i] = p_d

    out_dict = {
        "w_true_sub": w_at_sub,
        "w_true_loop": w_true_loop,
        "rpm_raw_loop": rpm_raw_loop,
        "rpm_filt_loop": rpm_filt_loop,
        "pow_loop": pow_loop,
        "u_del_loop": u_del_loop,
        "p_del_loop": p_del_loop,
        "pk_loop": pk_loop,
    }
    return out_dict


# =============================================================================
# 7. Full Decoupled 2-Part Stress-Test Matrix (6 Scenarios x 40 Bursts + 120 s)
# =============================================================================
def run_full_benchmark(n_bursts: int = 40, calm_sec: float = 120.0):
    t_start_all = time.time()
    print("=" * 78)
    print("STEP 1: Empirically Calibrated Plant Validation (Q25 & Q14 Oto Burst 1)")
    print("=" * 78)
    val_res, empirical_pulses = run_step1_validation()
    for k, v in val_res.items():
        print(
            f"  {k}: rpm_filt MAE={v['rpm_filt_mae']:.2f} RPM (r={v['rpm_filt_corr']:.4f}), "
            f"rpm_raw MAE={v['rpm_raw_mae']:.2f} RPM, pow MAE={v['pow_mae']:.4f} (r={v['pow_corr']:.4f})"
        )

    # Verify noise generator properties at 1x
    rng_chk = np.random.default_rng(12345)
    ts_chk = sample_loop_schedule(rng_chk, 400.0, SCENARIOS[0])
    n_chk = generate_encoder_noise(rng_chk, ts_chk, 1.0)
    r1_chk = float(np.corrcoef(n_chk[:-1], n_chk[1:])[0, 1])
    print(
        f"  Noise model verify (400s @ 1x): std={np.std(n_chk):.2f} RPM (target 14.5), "
        f"lag-1 r={r1_chk:.3f} (target -0.125)"
    )

    dt_sub = 0.001
    burst_dur = 2.0  # 0.55s settle + 4 balls (~0.62s) + 0.83s recovery/overshoot watch
    ts_sub_burst = np.arange(int(round(burst_dur / dt_sub)) + 1) * dt_sub
    ts_sub_calm = np.arange(int(round(calm_sec / dt_sub)) + 1) * dt_sub

    det_results: Dict[str, Dict[str, Dict]] = {}
    ctrl_results: Dict[str, Dict[str, Dict]] = {}
    sample_traces: Dict[str, Dict] = {}

    for s_idx, cfg in enumerate(SCENARIOS):
        t_s0 = time.time()
        print(f"\nRunning Scenario [{s_idx + 1}/{len(SCENARIOS)}]: {cfg.name} ...")
        rng = np.random.default_rng(20261220 + s_idx * 1000)

        # Pre-generate IDENTICAL paired Monte Carlo bursts + 120s calm/driving for fair comparison
        burst_seeds = []
        for b in range(n_bursts):
            ts_loop = sample_loop_schedule(rng, burst_dur, cfg)
            noise_loop = generate_encoder_noise(rng, ts_loop, cfg.noise_mult)
            t_first = 0.55 + float(rng.uniform(-0.03, 0.03))
            pulses = sample_ball_pulses(rng, empirical_pulses, t_first, cfg.burst_spacing, n_balls=4)
            ball_times = [p[0] for p in pulses]
            v_true_sub, v_meas_loop = generate_battery_profile(
                rng, ts_sub_burst, ts_loop, cfg, is_burst=True, ball_times=ball_times
            )
            d_ball_sub = build_disturbance_array(ts_sub_burst, pulses)
            feeding_loop = (ts_loop >= t_first - 0.15) & (ts_loop <= ball_times[-1] + 0.30)
            burst_seeds.append(
                (ts_loop, noise_loop, v_true_sub, v_meas_loop, d_ball_sub, feeding_loop, pulses)
            )

        # Pre-generate 120 s calm + driving scenario
        ts_calm = sample_loop_schedule(rng, calm_sec, cfg)
        noise_calm = generate_encoder_noise(rng, ts_calm, cfg.noise_mult)
        v_true_calm, v_meas_calm = generate_battery_profile(
            rng, ts_sub_calm, ts_calm, cfg, is_burst=False, ball_times=None
        )
        d_zero_calm = np.zeros(len(ts_sub_calm), dtype=np.float64)
        # Keep detectors ARMED (feeding=True) during 120s calm+driving so FA rate is genuinely tested!
        feed_calm_armed = np.ones(len(ts_calm), dtype=bool)

        # -----------------------------------------------------------------
        # PART A: Decoupled Detector Benchmark (all observe Baseline_FSA)
        # -----------------------------------------------------------------
        base_ctrl = FSABaseController()
        base_burst_runs = []
        for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in burst_seeds:
            ep = run_episode(base_ctrl, cfg, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
            base_burst_runs.append((ts_l, ep, fd_l, pulses))
        base_calm_ep = run_episode(
            base_ctrl, cfg, ts_calm, noise_calm, v_true_calm, v_meas_calm, d_zero_calm, feed_calm_armed
        )

        det_results[cfg.name] = {}
        for det in make_detectors():
            total_shots = 0
            detected_shots = 0
            latencies_ms = []
            burst_extra_fa = 0
            soft_pk_on_ball = []
            soft_pk_calm = []

            for (ts_l, ep, fd_l, pulses) in base_burst_runs:
                det.reset(init_rpm=TARGET_RPM)
                det_times = []
                ball_windows = [(p[0], p[0] + p[1]) for p in pulses]
                for i in range(len(ts_l)):
                    dt = float(ts_l[i] - ts_l[i - 1]) if i > 0 else cfg.dt_mean
                    js, pk = det.update(
                        float(ep["rpm_raw_loop"][i]),
                        float(ep["rpm_filt_loop"][i]),
                        float(ep["u_del_loop"][i]),
                        float(ep["p_del_loop"][i]),
                        TARGET_RPM,
                        bool(fd_l[i]),
                        dt,
                    )
                    t_now = float(ts_l[i])
                    if any(w0 + 0.025 <= t_now <= w1 + 0.020 for (w0, w1) in ball_windows):
                        soft_pk_on_ball.append(pk)
                    if js:
                        det_times.append(t_now)

                # 1-to-1 match detections to true ball onsets within [-10ms, +175ms]
                used_d = set()
                for p in pulses:
                    t_on = p[0]
                    total_shots += 1
                    best_j = None
                    best_lat = 1e9
                    for j, td in enumerate(det_times):
                        if j in used_d:
                            continue
                        lat = td - t_on
                        if -0.010 <= lat <= 0.175 and lat < best_lat:
                            best_lat = lat
                            best_j = j
                    if best_j is not None:
                        used_d.add(best_j)
                        detected_shots += 1
                        latencies_ms.append(max(0.0, best_lat * 1000.0))
                burst_extra_fa += max(0, len(det_times) - len(used_d))

            # 120 s calm + driving false alarm count (skip first 1.0 s warmup)
            det.reset(init_rpm=TARGET_RPM)
            fa_calm = 0
            for i in range(len(ts_calm)):
                dt = float(ts_calm[i] - ts_calm[i - 1]) if i > 0 else cfg.dt_mean
                js, pk = det.update(
                    float(base_calm_ep["rpm_raw_loop"][i]),
                    float(base_calm_ep["rpm_filt_loop"][i]),
                    float(base_calm_ep["u_del_loop"][i]),
                    float(base_calm_ep["p_del_loop"][i]),
                    TARGET_RPM,
                    True,
                    dt,
                )
                if ts_calm[i] >= 1.0:
                    soft_pk_calm.append(pk)
                    if js:
                        fa_calm += 1
            calm_eval_s = calm_sec - 1.0
            fa_per_100s = fa_calm * (100.0 / calm_eval_s)
            recall_pct = 100.0 * detected_shots / max(1, total_shots)
            med_lat = float(np.median(latencies_ms)) if latencies_ms else float("nan")
            p90_lat = float(np.percentile(latencies_ms, 90)) if latencies_ms else float("nan")
            det_results[cfg.name][det.name] = {
                "recall_pct": round(recall_pct, 2),
                "detected": int(detected_shots),
                "total_shots": int(total_shots),
                "fa_per_100s": round(fa_per_100s, 2),
                "fa_calm_count": int(fa_calm),
                "burst_extra_fa": int(burst_extra_fa),
                "med_latency_ms": round(med_lat, 1) if np.isfinite(med_lat) else None,
                "p90_latency_ms": round(p90_lat, 1) if np.isfinite(p90_lat) else None,
                "soft_p_ball_mean": round(float(np.mean(soft_pk_on_ball)), 3) if soft_pk_on_ball else 0.0,
                "soft_p_calm_mean": round(float(np.mean(soft_pk_calm)), 4) if soft_pk_calm else 0.0,
            }

        # -----------------------------------------------------------------
        # PART B: Controller / Recovery Architectures (8 Controllers)
        # -----------------------------------------------------------------
        ctrl_results[cfg.name] = {}
        save_trace_scen = cfg.name in ("S0_Nominal", "S2_Noise3x", "S5_BeltSlip40")
        if save_trace_scen:
            sample_traces[cfg.name] = {
                "burst_idx": 0,
                "ball_onsets_s": [round(p[0], 4) for p in burst_seeds[0][6]],
                "ball_durations_ms": [round(p[1] * 1000.0, 1) for p in burst_seeds[0][6]],
                "ball_areas_rpm": [round(p[2], 1) for p in burst_seeds[0][6]],
                "t_s": [round(float(x), 4) for x in burst_seeds[0][0]],
                "v_meas": [round(float(x), 3) for x in burst_seeds[0][3]],
                "controllers": {},
            }

        for ctrl in make_controllers():
            b2_errs = []
            b2_abs_errs = []
            worst_errs = []
            all_shot_abs_errs = []
            all_shot_signed_errs = []
            burst_window_maes = []
            max_ovs = []
            in_safe_window = 0
            total_shots = 0

            for b_idx, (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in enumerate(burst_seeds):
                ep = run_episode(ctrl, cfg, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
                w_sub = ep["w_true_sub"]

                # Evaluate true physical flywheel speed at exact ball contact t_onset
                burst_abs = []
                for k_ball, p in enumerate(pulses):
                    idx_c = min(len(w_sub) - 1, int(round(p[0] * 1000.0)))
                    err_c = float(w_sub[idx_c] - TARGET_RPM)
                    abs_c = abs(err_c)
                    all_shot_signed_errs.append(err_c)
                    all_shot_abs_errs.append(abs_c)
                    burst_abs.append(abs_c)
                    total_shots += 1
                    if abs_c <= SAFE_WINDOW_RPM:
                        in_safe_window += 1
                    if k_ball == 1:  # Ball 2
                        b2_errs.append(err_c)
                        b2_abs_errs.append(abs_c)
                worst_errs.append(max(burst_abs))

                # Overshoot during burst + 0.45 s recovery after Ball 1 onset
                i_ov0 = int(round(pulses[0][0] * 1000.0))
                i_ov1 = min(len(w_sub), int(round((pulses[-1][0] + 0.45) * 1000.0)))
                ov = max(0.0, float(np.max(w_sub[i_ov0:i_ov1]) - TARGET_RPM))
                max_ovs.append(ov)
                burst_window_maes.append(float(np.mean(np.abs(w_sub[i_ov0:i_ov1] - TARGET_RPM))))

                if save_trace_scen and b_idx == 0:
                    sample_traces[cfg.name]["controllers"][ctrl.name] = {
                        "w_true": [round(float(x), 1) for x in ep["w_true_loop"]],
                        "rpm_filt": [round(float(x), 1) for x in ep["rpm_filt_loop"]],
                        "pow": [round(float(x), 3) for x in ep["pow_loop"]],
                        "p_k": [round(float(x), 3) for x in ep["pk_loop"]],
                    }

            # 120 s calm/driving run for Calm Power Chatter std & calm RPM std
            calm_ep = run_episode(
                ctrl, cfg, ts_calm, noise_calm, v_true_calm, v_meas_calm, d_zero_calm, feed_calm_armed
            )
            calm_mask = ts_calm >= 2.0
            calm_pow_std = float(np.std(calm_ep["pow_loop"][calm_mask]))
            calm_rpm_std = float(np.std(calm_ep["w_true_loop"][calm_mask] - TARGET_RPM))

            ctrl_results[cfg.name][ctrl.name] = {
                "ball2_err_signed_rpm": round(float(np.mean(b2_errs)), 1),
                "ball2_err_mae_rpm": round(float(np.mean(b2_abs_errs)), 1),
                "worst_ball_err_rpm": round(float(np.mean(worst_errs)), 1),
                "burst_shot_mae_rpm": round(float(np.mean(all_shot_abs_errs)), 1),
                "burst_window_mae_rpm": round(float(np.mean(burst_window_maes)), 1),
                "max_overshoot_rpm": round(float(np.mean(max_ovs)), 1),
                "p95_overshoot_rpm": round(float(np.percentile(max_ovs, 95)), 1),
                "calm_pow_std": round(calm_pow_std, 4),
                "calm_rpm_std": round(calm_rpm_std, 1),
                "pct_in_safe_window": round(100.0 * in_safe_window / max(1, total_shots), 1),
            }

        print(f"  Completed {cfg.name} in {time.time() - t_s0:.1f}s")

    # Save structured JSON output
    out_dir = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.join(out_dir, "sim_results.json")
    payload = {
        "meta": {
            "n_bursts_per_scenario": n_bursts,
            "shots_per_scenario": n_bursts * 4,
            "calm_sec_per_scenario": calm_sec,
            "target_rpm": TARGET_RPM,
            "burst_spacing_ms": int(round(BURST_SPACING_S * 1000)),
            "safe_window_rpm": SAFE_WINDOW_RPM,
            "dt_sub_ms": 1.0,
            "plant_params": {
                "kS": NOM_KS,
                "kV": NOM_KV,
                "b0": NOM_B0,
                "tau_coast": NOM_TAU_COAST,
                "L_plant_nom": NOM_L_PLANT,
                "L_ctrl": NOM_L_CTRL,
                "tau_f": NOM_TAU_F,
            },
            "noise_verify": {
                "std_1x_rpm": round(float(np.std(n_chk)), 2),
                "lag1_autocorr": round(r1_chk, 3),
            },
            "runtime_sec": round(time.time() - t_start_all, 1),
        },
        "step1_validation": val_res,
        "part_a_detectors": det_results,
        "part_b_controllers": ctrl_results,
        "sample_traces": sample_traces,
    }
    with open(out_path, "w") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved full results & traces to: {out_path} (total runtime {payload['meta']['runtime_sec']}s)")
    print_summary_tables(payload)


def print_summary_tables(payload: Dict):
    print("\n" + "=" * 95)
    print("PART A: DETECTOR STRESS-TEST MATRIX (Recall % | FA/100s | Med Latency ms)")
    print("=" * 95)
    scen_names = [s.name for s in SCENARIOS]
    det_names = list(payload["part_a_detectors"][scen_names[0]].keys())
    hdr = f"{'Detector':<15} | " + " | ".join(f"{s:<19}" for s in scen_names)
    print(hdr)
    print("-" * len(hdr))
    for d in det_names:
        cells = []
        for s in scen_names:
            r = payload["part_a_detectors"][s][d]
            lat = f"{r['med_latency_ms']:.0f}" if r["med_latency_ms"] is not None else "—"
            cells.append(f"{r['recall_pct']:5.1f}% {r['fa_per_100s']:5.1f} {lat:>4}ms")
        print(f"{d:<15} | " + " | ".join(f"{c:<19}" for c in cells))

    print("\n" + "=" * 110)
    print("PART B: CONTROLLER STRESS-TEST MATRIX")
    print("=" * 110)
    ctrl_names = list(payload["part_b_controllers"][scen_names[0]].keys())
    for s in scen_names:
        print(f"\n--- {s} ---")
        print(
            f"{'Controller':<21} | {'B2 Err':>7} | {'Worst':>6} | {'ShotMAE':>7} | "
            f"{'MaxOv':>6} | {'%±64.3':>6} | {'CalmPstd':>8} | {'CalmWstd':>8}"
        )
        print("-" * 86)
        for c in ctrl_names:
            r = payload["part_b_controllers"][s][c]
            print(
                f"{c:<21} | {r['ball2_err_signed_rpm']:+7.1f} | {r['worst_ball_err_rpm']:6.1f} | "
                f"{r['burst_shot_mae_rpm']:7.1f} | {r['max_overshoot_rpm']:6.1f} | "
                f"{r['pct_in_safe_window']:5.1f}% | {r['calm_pow_std']:8.4f} | {r['calm_rpm_std']:8.1f}"
            )


if __name__ == "__main__":
    run_full_benchmark(n_bursts=40, calm_sec=120.0)
