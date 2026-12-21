#!/usr/bin/env python3
"""
Experiment 4: Cross-Robot Portability Audit across 5 Completely Different FTC Flywheels.

Self-contained cross-robot benchmark comparing legacy vs dt/noise/inertia-invariant FSA + HMM_Duration.

Tests:
  Part 1 (Current FsaShooter.java / ShooterTunarOpMode.java formulas as-is):
    - Baseline_FSA (no WriteStamp)
    - Fixed_Alpha_065 (current hardcoded alpha=0.65, out-of-box auto 0.08*target)
    - Fixed_Alpha_065_Cal (hardcoded alpha=0.65, WITH BallTunar drop/dur calibration)
    - Online_DuBall (direct innovation: uStored = uEff - pBall * min(uEff - uEq, max(0, -r)/(b0*dt)))
    - BallTunar_AutoAlpha (4-ball calibration -> alpha = clamp(drop/(b0*dur*uHeadroom), 0.25, 1.0))
    - Hybrid_AutoAlpha_DuBall (blends/caps Online_DuBall with BallTunar calibration)
    - Oracle_BallKnow (physical ceiling for each robot)

  Part 2 (Portability-Fixed Gains + dt/Noise/2600RPM-Invariant HMM_Duration):
    Verifies exact fixes for any kQ / kP / HMM_Duration breakages found at 20 Hz,
    100 Hz + 2x noise, 2600 RPM heavy steel, or light stealth wheels.
"""

import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

NOM_V_NOM = 12.0
NOM_V_MIN = 8.0
NOM_V_MAX = 14.5
BURST_SPACING_S = 0.220
N_BURSTS = 30
CALM_SEC = 60.0


# =============================================================================
# 1. Five FTC Robot Archetypes
# =============================================================================
@dataclass
class RobotSpec:
    name: str
    desc: str
    b0: float
    tau: float
    kS: float
    kV: float
    target_rpm: float
    target_drop_rpm: float  # desired closed-loop observed ball RPM drop (positive magnitude)
    ball_dur_s: float
    dt_mean: float
    dt_std: float
    dt_min: float
    dt_max: float
    l_plant: float
    noise_mult: float = 1.0
    # Calibrated impulse area (auto-solved so baseline closed-loop dip == target_drop_rpm)
    ball_area_nom: float = 0.0


ROBOTS: List[RobotSpec] = [
    RobotSpec(
        name="R1_HeavySteel",
        desc="2-motor heavy steel (2600 RPM, -42 RPM dip, 65ms, 24ms loop)",
        b0=2200.0,
        tau=1.40,
        kS=0.18,
        kV=2.1e-4,
        target_rpm=2600.0,
        target_drop_rpm=42.0,
        ball_dur_s=0.065,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        l_plant=0.038,
        noise_mult=1.0,
    ),
    RobotSpec(
        name="R2_Zaganos",
        desc="ZAGANOS BIOBUZZ baseline (1403 RPM, -105 RPM dip, 78ms, 24ms loop)",
        b0=4463.0,
        tau=0.79,
        kS=0.2628,
        kV=2.81e-4,
        target_rpm=1403.0,
        target_drop_rpm=105.0,
        ball_dur_s=0.078,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        l_plant=0.038,
        noise_mult=1.0,
    ),
    RobotSpec(
        name="R3_LightStealth",
        desc="1-motor light Stealth (2200 RPM, -270 RPM dip, 90ms, 24ms loop)",
        b0=7800.0,
        tau=0.35,
        kS=0.14,
        kV=1.8e-4,
        target_rpm=2200.0,
        target_drop_rpm=270.0,
        ball_dur_s=0.090,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        l_plant=0.038,
        noise_mult=1.0,
    ),
    RobotSpec(
        name="R4_SlowLoop20Hz",
        desc="Medium robot, sluggish 20Hz OpMode (1500 RPM, -115 RPM dip, 50ms loop, L=45ms)",
        b0=4000.0,
        tau=0.75,
        kS=0.22,
        kV=2.5e-4,
        target_rpm=1500.0,
        target_drop_rpm=115.0,
        ball_dur_s=0.080,
        dt_mean=0.050,
        dt_std=0.006,
        dt_min=0.036,
        dt_max=0.068,
        l_plant=0.045,
        noise_mult=1.0,
    ),
    RobotSpec(
        name="R5_FastLoop100Hz_LongLag",
        desc="Fast 100Hz Lynx bulk-read + long lag + 2x noise (1800 RPM, -110 RPM dip, 10ms loop, L=65ms)",
        b0=4800.0,
        tau=0.65,
        kS=0.20,
        kV=2.3e-4,
        target_rpm=1800.0,
        target_drop_rpm=110.0,
        ball_dur_s=0.078,
        dt_mean=0.010,
        dt_std=0.0015,
        dt_min=0.007,
        dt_max=0.015,
        l_plant=0.065,
        noise_mult=2.0,
    ),
]


@dataclass
class SynthGains:
    kS: float
    kV: float
    kP: float
    kI: float
    kQ: float
    dead_time_sec: float
    b0: float
    coast_tau_sec: float
    rpm_filter_tau_sec: float
    noise_std_raw: float
    noise_std_filt: float
    headroom_12v: float
    lam_eff: float


# =============================================================================
# 2. Signal Generators & 1 ms Sub-Stepped Generic Flywheel Plant
# =============================================================================
def sample_loop_schedule(rng: np.random.Generator, duration: float, r: RobotSpec) -> np.ndarray:
    ts = [0.0]
    t = 0.0
    while t < duration:
        dt = float(np.clip(rng.normal(r.dt_mean, r.dt_std), r.dt_min, r.dt_max))
        t += dt
        ts.append(t)
    return np.array(ts, dtype=np.float64)


def generate_encoder_noise(rng: np.random.Generator, ts: np.ndarray, r: RobotSpec) -> np.ndarray:
    """Same calibrated FTC encoder noise model (14.5 RPM @ 1x, 29.0 RPM @ 2x)."""
    phi0 = rng.uniform(0.0, 2.0 * math.pi)
    # 1x shaft-rev ripple frequency scales roughly with target RPM (16 Hz @ 1403 RPM -> ~16-30 Hz)
    f_rev = max(12.0, r.target_rpm / 60.0 * 0.7)
    ripple = 8.4 * np.sin(2.0 * math.pi * f_rev * ts + phi0)
    white = rng.normal(0.0, 13.23, size=len(ts))
    return r.noise_mult * (ripple + white)


def generate_battery_profile(
    rng: np.random.Generator,
    ts_sub: np.ndarray,
    ts_loop: np.ndarray,
    is_burst: bool,
    ball_times: Optional[List[float]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    n_sub = len(ts_sub)
    if is_burst:
        t0 = ball_times[0] - 0.10 if ball_times else 0.50
        t1 = ball_times[-1] + 0.20 if ball_times else 1.50
        frac = np.clip((ts_sub - t0) / max(0.2, t1 - t0), 0.0, 1.0)
        v_true = 11.5 - 1.0 * frac  # 11.5 -> 10.5 V
        if ball_times:
            for tb in ball_times:
                mask = (ts_sub >= tb) & (ts_sub <= tb + 0.12)
                v_true[mask] -= 0.22 * np.sin(math.pi * (ts_sub[mask] - tb) / 0.12)
    else:
        v_true = np.full(n_sub, 11.8, dtype=np.float64)
        v_true -= 0.35 * (ts_sub / max(1.0, ts_sub[-1]))
        t_cur = 2.0
        while t_cur < ts_sub[-1] - 1.5:
            dur = float(rng.uniform(0.35, 0.90))
            depth = float(rng.uniform(0.6, 1.3))
            mask = (ts_sub >= t_cur) & (ts_sub <= t_cur + dur)
            phase = (ts_sub[mask] - t_cur) / dur
            v_true[mask] -= depth * np.sin(math.pi * phase) ** 0.7
            t_cur += float(rng.uniform(3.2, 7.0))
        v_true = np.clip(v_true, 8.8, 12.8)

    v_meas = np.zeros(len(ts_loop), dtype=np.float64)
    last_t = -1.0
    cached_v = float(v_true[0])
    dt_sub = ts_sub[1] - ts_sub[0]
    for i, t in enumerate(ts_loop):
        if t - last_t >= 0.050 - 1e-9 or i == 0:
            sub_idx = min(n_sub - 1, int(round(t / dt_sub)))
            cached_v = float(v_true[sub_idx] + rng.normal(0.0, 0.06))
            last_t = t
        v_meas[i] = cached_v
    return v_true, v_meas


def sample_robot_pulses(
    rng: np.random.Generator,
    r: RobotSpec,
    t_first: float,
    spacing: float = BURST_SPACING_S,
    n_balls: int = 4,
) -> List[Tuple[float, float, float, float]]:
    pulses = []
    t_cur = t_first
    for _ in range(n_balls):
        dur = float(np.clip(r.ball_dur_s * rng.uniform(0.88, 1.12), 0.045, 0.130))
        area = float(r.ball_area_nom * rng.uniform(0.86, 1.16))
        skew = float(rng.uniform(0.78, 1.15))
        pulses.append((t_cur, dur, area, skew))
        t_cur += spacing + float(rng.uniform(-0.008, 0.008))
    return pulses


def build_disturbance_array(
    ts_sub: np.ndarray, pulses: List[Tuple[float, float, float, float]]
) -> np.ndarray:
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
        p_exp = 1.2 * skew
        q_exp = 1.6 / skew
        raw_shape = np.zeros_like(u)
        uv = u[valid]
        raw_shape[valid] = (uv ** p_exp) * ((1.0 - uv) ** q_exp)
        norm = np.sum(raw_shape) * dt_sub
        if norm > 1e-12:
            d[i0:i1] += area * (raw_shape / norm)
    return d


def run_robot_episode(
    robot: RobotSpec,
    ctrl,
    ts_loop: np.ndarray,
    noise_loop: np.ndarray,
    v_true_sub: np.ndarray,
    v_meas_loop: np.ndarray,
    d_ball_sub: np.ndarray,
    feeding_loop: np.ndarray,
) -> Dict:
    if hasattr(ctrl, "set_oracle_context"):
        ctrl.set_oracle_context(d_ball_sub=d_ball_sub, l_plant=robot.l_plant)

    dt_sub = 0.001
    n_sub = len(v_true_sub)
    delay_steps = int(round(robot.l_plant / dt_sub))

    v0 = float(v_true_sub[0])
    u_eq0 = robot.kS + robot.kV * robot.target_rpm
    p_init = min(1.0, max(0.0, u_eq0 * NOM_V_NOM / v0))

    p_buf = np.full(n_sub + delay_steps + 5, p_init, dtype=np.float64)
    w = robot.target_rpm
    p_cmd = p_init
    ctrl.reset(init_rpm=robot.target_rpm, init_v=float(v_meas_loop[0]), dt_init=robot.dt_mean)

    m_loops = len(ts_loop)
    w_true_loop = np.zeros(m_loops, dtype=np.float64)
    rpm_raw_loop = np.zeros(m_loops, dtype=np.float64)
    rpm_filt_loop = np.zeros(m_loops, dtype=np.float64)
    pow_loop = np.zeros(m_loops, dtype=np.float64)
    p_ball_loop = np.zeros(m_loops, dtype=np.float64)
    w_at_sub = np.zeros(n_sub, dtype=np.float64)

    kS = robot.kS
    kV = robot.kV
    b0 = robot.b0
    tau_c_inv = 1.0 / robot.tau
    inv_12 = 1.0 / NOM_V_NOM
    cur_sub = 0

    for i in range(m_loops):
        t_i = float(ts_loop[i])
        target_sub = min(n_sub - 1, int(round(t_i * 1000.0)))
        while cur_sub < target_sub:
            p_buf[cur_sub + delay_steps] = p_cmd
            p_del = p_buf[cur_sub]
            v_motor = float(v_true_sub[cur_sub])
            if p_del <= 1e-4:
                dw = -w * tau_c_inv - d_ball_sub[cur_sub]
            else:
                u12 = p_del * v_motor * inv_12
                dw = b0 * (u12 - (kS + kV * w)) - d_ball_sub[cur_sub]
            w = max(0.0, w + dw * dt_sub)
            w_at_sub[cur_sub] = w
            cur_sub += 1
        w_at_sub[cur_sub] = w

        dt = float(ts_loop[i] - ts_loop[i - 1]) if i > 0 else robot.dt_mean
        raw = max(0.0, w + float(noise_loop[i]))
        if hasattr(ctrl, "set_oracle_step_state"):
            ctrl.set_oracle_step_state(t_now=t_i, w_true=w)
        out, info = ctrl.step(raw, float(v_meas_loop[i]), robot.target_rpm, bool(feeding_loop[i]), dt)
        p_cmd = out

        w_true_loop[i] = w
        rpm_raw_loop[i] = raw
        rpm_filt_loop[i] = info["rpm_f"]
        pow_loop[i] = out
        p_ball_loop[i] = info.get("p_ball", 0.0)

    return {
        "w_true_sub": w_at_sub,
        "w_true_loop": w_true_loop,
        "rpm_raw_loop": rpm_raw_loop,
        "rpm_filt_loop": rpm_filt_loop,
        "pow_loop": pow_loop,
        "p_ball_loop": p_ball_loop,
    }


# =============================================================================
# 3. Exact ShooterTunarOpMode Gain Synthesis (Current Java vs Fixed)
# =============================================================================
def estimate_filtered_noise_std(r: RobotSpec, tau_f: float) -> Tuple[float, float]:
    """Simulate Stage 3 NOISE (FF-only hold) to get exact noiseStdRaw & noiseStdFilt."""
    rng = np.random.default_rng(12345)
    ts = sample_loop_schedule(rng, 10.0, r)
    n_raw = generate_encoder_noise(rng, ts, r)
    f = 0.0
    n_filt = np.zeros_like(n_raw)
    for i in range(len(ts)):
        dt = float(ts[i] - ts[i - 1]) if i > 0 else r.dt_mean
        if tau_f > 0.0 and 0.0 < dt < 0.10:
            f += (dt / (tau_f + dt)) * (n_raw[i] - f)
        else:
            f = n_raw[i]
        n_filt[i] = f
    m = ts >= 1.0
    return float(np.std(n_raw[m])), float(np.std(n_filt[m]))


def synthesize_gains_current_java(r: RobotSpec) -> SynthGains:
    """EXACT formulas from ShooterTunarOpMode.java lines 343-352."""
    tau_f = 0.028
    noise_raw, noise_filt = estimate_filtered_noise_std(r, tau_f)
    # Pulse-ID measures physical dead-time + ZOH half-step (~0.5*dt)
    dead = float(np.clip(r.l_plant + 0.5 * r.dt_mean, 0.025, 0.140))
    noise_eff = max(2.0, noise_filt / 1.5)
    kp_fsa = min(1.0 / (r.b0 * 0.095), 0.018 / noise_eff)
    headroom = max(0.20, 1.0 - (r.kS + r.kV * r.target_rpm))
    kq_full = min(headroom / (25.0 * 25.0), 0.11 / max(50.0, r.b0 * dead))
    kQ = 0.30 * kq_full
    kI = 0.0005
    return SynthGains(
        kS=r.kS,
        kV=r.kV,
        kP=kp_fsa,
        kI=kI,
        kQ=kQ,
        dead_time_sec=dead,
        b0=r.b0,
        coast_tau_sec=r.tau,
        rpm_filter_tau_sec=tau_f,
        noise_std_raw=noise_raw,
        noise_std_filt=noise_filt,
        headroom_12v=headroom,
        lam_eff=1.0 / (r.b0 * kp_fsa),
    )


def synthesize_gains_fixed(r: RobotSpec) -> SynthGains:
    """
    Portability-fixed Tunar synthesis:
      1) Adaptive LPF tau_f = max(0.028, 0.028 * (noise_raw / 14.5)**0.5) if noisy, or keep 0.028
         (keep tau_f = 0.028 for apples-to-apples, or slightly higher only if noise > 22 RPM -> actually
          keep tau_f = 0.028 and fix kP/kQ noise caps directly so lag stays low!).
      2) lam = max(0.095, 2.2 * dt_mean, 1.35 * dead): prevents 20 Hz (50ms) and LongLag (65ms) instability!
      3) kP = min(1.0 / (b0 * lam), 0.016 / noise_eff)
      4) kQ: scale by BOTH b0*(dead + 0.5*dt) AND noise^2 cap so 2x noise never chatters!
         kq_full = min(headroom / (25.0**2), 0.11 / max(50.0, b0 * (dead + 0.5 * dt_mean)), 0.012 / (noise_filt**2))
         kQ = 0.30 * kq_full (wait: let's check noise_filt^2 cap: at noise_filt=8 -> 0.012/64 = 0.000187;
         at noise_filt=12 -> 0.012/144 = 0.000083; so kQ = min(0.30*kq_dyn, 0.012/(noise_filt**2))!)
      5) kI scaled by b0: kI = 0.0005 * (4463.0 / b0) clipped to [0.00025, 0.0012] so integral bandwidth is b0-invariant!
    """
    tau_f = 0.028
    noise_raw, noise_filt = estimate_filtered_noise_std(r, tau_f)
    dead = float(np.clip(r.l_plant + 0.5 * r.dt_mean, 0.025, 0.140))
    noise_eff = max(2.0, noise_filt / 1.5)
    lam = max(0.095, 2.2 * r.dt_mean, 1.35 * dead)
    kp_fsa = min(1.0 / (r.b0 * lam), 0.018 / noise_eff)
    headroom = max(0.20, 1.0 - (r.kS + r.kV * r.target_rpm))
    kq_dyn = min(headroom / (25.0 * 25.0), 0.11 / max(50.0, r.b0 * (dead + 0.5 * r.dt_mean)))
    # Noise-safe kQ cap: at 2-sigma calm noise (err = 2*noise_filt), quad <= 0.018 power!
    kq_noise_cap = 0.018 / max(36.0, (2.0 * noise_filt) ** 2)
    kQ = min(0.30 * kq_dyn, kq_noise_cap)
    kI = float(np.clip(0.0005 * (4463.0 / r.b0), 0.00025, 0.0012))
    return SynthGains(
        kS=r.kS,
        kV=r.kV,
        kP=kp_fsa,
        kI=kI,
        kQ=kQ,
        dead_time_sec=dead,
        b0=r.b0,
        coast_tau_sec=r.tau,
        rpm_filter_tau_sec=tau_f,
        noise_std_raw=noise_raw,
        noise_std_filt=noise_filt,
        headroom_12v=headroom,
        lam_eff=1.0 / (r.b0 * kp_fsa),
    )


# =============================================================================
# 4. Exact Port of FsaShooter.java Controller + HMM_Duration (Current & Fixed)
# =============================================================================
class FsaShooterSim:
    """
    Faithful Python port of FsaShooter.java supporting:
      - mode="baseline"         : Baseline_FSA (ballDetectionEnabled=False)
      - mode="fixed_alpha"      : WriteStamp with fixed alpha (0.65)
      - mode="online_duball"    : uStored = uEff - pBall * min(uEff - uEq, max(0, yDrop)/(b0*dt))
      - mode="auto_alpha"       : WriteStamp with BallTunar auto-alpha
      - mode="hybrid"           : BallTunar + Online_DuBall hybrid
      - mode="oracle"           : Oracle_BallKnow (knows exact d_ball(t) inside FSA prediction)
    """

    def __init__(
        self,
        name: str,
        g: SynthGains,
        mode: str,
        alpha: float = 0.65,
        expected_ball_drop_rpm: float = 0.0,  # <= 0 => FsaShooter auto rule
        ball_duration_sec: float = 0.080,
        fixed_portability: bool = False,
        l_plant_true: float = 0.038,
    ):
        self.name = name
        self.g = g
        self.mode = mode
        self.alpha = alpha
        self.expected_ball_drop_rpm = expected_ball_drop_rpm
        self.ball_duration_sec = ball_duration_sec
        self.fixed_portability = fixed_portability
        self.l_plant_true = l_plant_true

        # Oracle context
        self.d_ball_sub: Optional[np.ndarray] = None
        self.t_now = 0.0
        self.w_true = 0.0
        self.l_plant = l_plant_true

        self.reset(1400.0, 11.5, 0.024)

    def set_oracle_context(self, d_ball_sub, l_plant: float = 0.038):
        self.d_ball_sub = d_ball_sub
        self.l_plant = l_plant

    def set_oracle_step_state(self, t_now: float, w_true: float):
        self.t_now = t_now
        self.w_true = w_true

    def reset(self, init_rpm: float = 1400.0, init_v: float = 11.5, dt_init: float = 0.024):
        self.rpm = init_rpm
        self.raw_rpm = init_rpm
        self.integ = 0.0
        self.integ_tgt = init_rpm
        self.power = 0.0

        self.hist_u: List[float] = []
        self.obs_u: List[float] = []
        self.hist_p: List[float] = []
        self.hist_dt: List[float] = []

        vComp = min(NOM_V_MAX, max(NOM_V_MIN, init_v))
        u_eq = self.g.kS + self.g.kV * init_rpm
        p_eq = min(1.0, max(0.0, u_eq * NOM_V_NOM / vComp))
        u_eff = p_eq * vComp / NOM_V_NOM
        n_fill = max(8, int(math.ceil(0.25 / max(0.005, dt_init))))
        for _ in range(n_fill):
            self.hist_u.append(u_eff)
            self.obs_u.append(u_eff)
            self.hist_p.append(p_eq)
            self.hist_dt.append(dt_init)

        # HMM_Duration state (exact FsaShooter.java fields)
        self.hmm = [0.0] * 10
        self.hmm[0] = 0.99
        self.hmm[7] = 0.01
        self.det_init = False
        self.kf_w = init_rpm
        self.kf_p = max(4.0, self.g.noise_std_raw) ** 2
        self.r_est_var = max(3.0, self.g.noise_std_raw) ** 2
        self.d_fault_est = max(180.0, 0.09 * self.g.b0)
        self.p_ball = 0.0
        self.p_fault = 0.0
        self.p_fault_regime = 0.0
        self.ball_cooldown = 0.0
        self.y_drop_last = 0.0
        self.du_ball_ema = 0.0
        # For fixed_portability bucketed HMM tick (fixes 100 Hz + 2x noise SNR)
        self.raw_buf: List[Tuple[float, float, float]] = []
        self.acc_dt = 0.0
        self.acc_raw = 0.0
        self.acc_u = 0.0
        self.acc_p = 0.0
        self.acc_n = 0
        self.dt_tick = dt_init
        self.du_last = 0.0
        self.t_in_ball = 0.0

    def _lookup_delayed_obs(self, delay_sec: float, dt: float) -> Tuple[float, float]:
        if not self.hist_dt:
            return self.g.kS + self.g.kV * self.rpm, 0.5
        if not self.fixed_portability:
            # EXACT FsaShooter.java lines 456-464 (ceiling lookup)
            span = 0.0
            idx = len(self.hist_dt) - 1
            for k in range(1, len(self.hist_dt) + 1):
                idx = len(self.hist_dt) - k
                span += self.hist_dt[idx]
                if span >= delay_sec:
                    break
            return self.obs_u[idx], self.hist_p[idx]
        else:
            # FIXED: Time-averaged / centered lookup over [L_plant, L_plant + dt]
            # Because dead_time_sec = L_plant + 0.5*dt, we want the command that acted
            # on the flywheel during the last interval [t-dt, t], i.e. commanded during
            # [t - L_plant - dt, t - L_plant] = [t - dead_time - 0.5*dt, t - dead_time + 0.5*dt].
            t_hi = max(0.0, delay_sec - 0.5 * dt)
            t_lo = t_hi + dt
            age = 0.0
            u_acc = 0.0
            p_acc = 0.0
            w_acc = 0.0
            for k in range(1, len(self.hist_dt) + 1):
                idx = len(self.hist_dt) - k
                a0 = age
                a1 = age + self.hist_dt[idx]
                ov = max(0.0, min(a1, t_lo) - max(a0, t_hi))
                if ov > 0.0:
                    u_acc += self.obs_u[idx] * ov
                    p_acc += self.hist_p[idx] * ov
                    w_acc += ov
                age = a1
                if age >= t_lo:
                    break
            if w_acc > 1e-9:
                return u_acc / w_acc, p_acc / w_acc
            return self.obs_u[0], self.hist_p[0]

    def _predict_rpm(self, meas_rpm: float, dist_u: float) -> float:
        g = self.g
        if g.dead_time_sec <= 0.0 or g.b0 <= 0.0 or not self.hist_dt:
            return meas_rpm
        if self.mode == "oracle":
            horizon = self.l_plant + max(0.0, g.rpm_filter_tau_sec)
        else:
            horizon = g.dead_time_sec + max(0.0, g.rpm_filter_tau_sec)
        span = 0.0
        used = 0
        for k in range(1, len(self.hist_dt) + 1):
            span += self.hist_dt[-k]
            used = k
            if span >= horizon:
                break
        excess = max(0.0, span - horizon)
        coast_tau = max(0.15, g.coast_tau_sec)
        w = meas_rpm
        t_ahead = 0.0
        t_start_pred = self.t_now - g.rpm_filter_tau_sec
        d_sub = self.d_ball_sub
        n_sub = len(d_sub) if d_sub is not None else 0

        for k in range(used, 0, -1):
            sdt = max(0.0, self.hist_dt[-k] - excess) if k == used else self.hist_dt[-k]
            if sdt <= 0.0:
                continue
            if self.hist_p[-k] <= 1e-4:
                dw = -w / coast_tau
            else:
                dw = g.b0 * (self.hist_u[-k] - (g.kS + g.kV * w + dist_u))
            if self.mode == "oracle" and d_sub is not None and n_sub > 0:
                i0 = max(0, min(n_sub - 1, int(round((t_start_pred + t_ahead) * 1000.0))))
                i1 = max(i0 + 1, min(n_sub, i0 + max(1, int(round(sdt * 1000.0)))))
                dw -= float(np.mean(d_sub[i0:i1]))
            w = max(0.0, w + dw * sdt)
            t_ahead += sdt
        return w

    def _update_hmm_current_java(
        self, u_del: float, p_del: float, target: float, feeding: bool, dt: float
    ) -> Tuple[float, float]:
        """EXACT line-for-line port of FsaShooter.java lines 491-620."""
        g = self.g
        if not self.det_init or dt <= 1e-4:
            self.kf_w = self.raw_rpm
            self.kf_p = max(4.0, g.noise_std_raw) ** 2
            self.det_init = True
            self.p_ball = 0.0
            self.y_drop_last = 0.0
            return 0.0, 0.0

        b0 = max(200.0, g.b0)
        coast_tau = max(0.15, g.coast_tau_sec)
        noise_floor = max(3.0, g.noise_std_raw)
        r_floor_var = noise_floor * noise_floor

        a_nom = (-self.kf_w / coast_tau) if p_del <= 1e-4 else b0 * (u_del - (g.kS + g.kV * self.kf_w))
        F = max(0.5, 1.0 - (dt / coast_tau if p_del <= 1e-4 else b0 * g.kV * dt))
        wp = max(0.0, self.kf_w + a_nom * dt)
        q_std = max(60.0, 0.04 * b0)
        Pp = F * F * self.kf_p + (q_std * dt) ** 2 + 0.08 * r_floor_var
        r_use = max(r_floor_var, 1.18 * self.r_est_var)
        s_obs = Pp + r_use
        y_drop = wp - self.raw_rpm

        active_ball = (self.mode != "baseline") and target > 300.0
        t_ball = max(0.035, self.ball_duration_sec)
        p_b_adv = min(0.98, 1.0 - math.exp(-(4.0 / t_ball) * dt))
        p_r_adv = min(0.98, 1.0 - math.exp(-(2.0 / (0.75 * t_ball)) * dt))
        p_f_adv = min(0.95, 1.0 - math.exp(-8.5 * dt))
        p_b_ent = (1.0 - math.exp(-(1.8 if feeding else 0.15) * dt)) if active_ball else 0.0
        p_f_ent = 1.0 - math.exp(-0.50 * dt) if target > 300.0 else 0.0
        p_f_exit = 1.0 - math.exp(-0.80 * dt)

        hmm = self.hmm
        pred = [0.0] * 10
        pred[0] += hmm[0] * max(1e-4, 1.0 - p_b_ent - p_f_ent)
        pred[1] += hmm[0] * p_b_ent
        pred[7] += hmm[0] * p_f_ent

        pred[1] += hmm[1] * (1.0 - p_b_adv)
        pred[2] += hmm[1] * (0.88 * p_b_adv)
        pred[5] += hmm[1] * (0.12 * p_b_adv)
        pred[2] += hmm[2] * (1.0 - p_b_adv)
        pred[3] += hmm[2] * (0.82 * p_b_adv)
        pred[5] += hmm[2] * (0.18 * p_b_adv)
        pred[3] += hmm[3] * (1.0 - p_b_adv)
        pred[4] += hmm[3] * (0.65 * p_b_adv)
        pred[5] += hmm[3] * (0.35 * p_b_adv)
        pred[4] += hmm[4] * (1.0 - p_b_adv)
        pred[5] += hmm[4] * p_b_adv

        pred[5] += hmm[5] * (1.0 - p_r_adv)
        pred[6] += hmm[5] * p_r_adv
        pred[6] += hmm[6] * (1.0 - p_r_adv)
        pred[0] += hmm[6] * p_r_adv * (1.0 - 0.30 * self.p_fault_regime)
        pred[9] += hmm[6] * p_r_adv * (0.30 * self.p_fault_regime)

        pred[7] += hmm[7] * (1.0 - p_f_adv)
        pred[8] += hmm[7] * (0.80 * p_f_adv)
        pred[0] += hmm[7] * (0.20 * p_f_adv)
        pred[8] += hmm[8] * (1.0 - p_f_adv)
        pred[9] += hmm[8] * (0.82 * p_f_adv)
        pred[0] += hmm[8] * (0.18 * p_f_adv)
        pred[9] += hmm[9] * max(1e-4, 1.0 - p_f_exit - p_b_ent)
        pred[1] += hmm[9] * p_b_ent
        pred[0] += hmm[9] * p_f_exit

        exp_drop = (
            self.expected_ball_drop_rpm
            if self.expected_ball_drop_rpm > 0.0
            else max(40.0, 0.08 * target)
        )
        d_ball = exp_drop / t_ball
        d_base = self.d_fault_est * self.p_fault_regime
        means = [
            0.0,
            0.78 * d_ball + d_base,
            1.18 * d_ball + d_base,
            1.05 * d_ball + d_base,
            0.60 * d_ball + d_base,
            d_base,
            d_base,
            0.75 * self.d_fault_est,
            0.75 * self.d_fault_est,
            0.75 * self.d_fault_est,
        ]
        b_var = (0.32 * d_ball * dt) ** 2
        f_var = (max(120.0, 0.06 * b0) * dt) ** 2
        evars = [0.0, b_var, b_var, b_var, b_var, f_var, f_var, f_var, f_var, f_var]

        logs = [0.0] * 10
        max_log = -1e18
        for j in range(10):
            vj = s_obs + evars[j]
            er = y_drop - means[j] * dt
            z2 = min(16.0, (er * er) / vj)
            logs[j] = -0.5 * math.log(vj) - 0.5 * z2 + math.log(max(1e-15, pred[j]))
            if logs[j] > max_log:
                max_log = logs[j]
        tot = 0.0
        for j in range(10):
            hmm[j] = math.exp(logs[j] - max_log)
            tot += hmm[j]
        inv_tot = 1.0 / max(1e-15, tot)
        for j in range(10):
            hmm[j] *= inv_tot

        self.p_ball = (hmm[1] + hmm[2] + hmm[3] + hmm[4]) if active_ball else 0.0
        p_rec = hmm[5] + hmm[6]
        p_fault_raw = hmm[9] + 0.35 * hmm[8]

        K = Pp / s_obs
        w_exp = wp - (self.p_ball * d_ball) * dt
        self.kf_w = max(0.0, w_exp + K * (self.raw_rpm - w_exp))
        self.kf_p = max(1.0, (1.0 - K) * Pp)

        if self.p_ball > 0.25:
            self.ball_cooldown = max(0.09, 1.2 * t_ball)
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        non_ball = (self.p_ball < 0.10) and (self.ball_cooldown <= 0.0) and (p_rec < 0.35)
        d_fault_nom = max(180.0, 0.09 * b0)
        if target > 300.0 and non_ball:
            self.p_fault_regime += (1.0 - math.exp(-dt / 0.12)) * (p_fault_raw - self.p_fault_regime)
            if p_fault_raw > 0.25:
                d_obs = float(np.clip((y_drop / max(dt, 0.010)) / 0.75, 0.5 * d_fault_nom, 0.40 * b0))
                self.d_fault_est += (1.0 - math.exp(-dt / 0.25)) * (d_obs - self.d_fault_est)
            else:
                self.d_fault_est += (1.0 - math.exp(-dt / 0.60)) * (d_fault_nom - self.d_fault_est)
        self.p_fault = max(hmm[9], self.p_fault_regime)

        if non_ball and self.p_fault < 0.25 and abs(y_drop) < 6.0 * noise_floor:
            est_r = float(np.clip(y_drop * y_drop - max(0.0, s_obs - r_use), r_floor_var, 16.0 * r_floor_var))
            self.r_est_var += (1.0 - math.exp(-dt / 0.50)) * (est_r - self.r_est_var)

        self.y_drop_last = y_drop
        return self.p_ball, y_drop

    def _update_hmm_fixed(
        self, u_del: float, p_del: float, target: float, feeding: bool, dt: float
    ) -> Tuple[float, float]:
        """
        Portability-Fixed HMM_Duration (fixes 20 Hz, 100 Hz + 2x noise, and 2600 RPM):
          Fix 1 (20 Hz / large dt): Multi-stage Erlang matrix exponential!
            At dt=50ms with tBall=80ms, rate r = 4/tBall = 50/s -> r*dt = 2.5 stages/step!
            Instead of clamping to <=1 stage/step (which forced 160-200ms min duration at 20Hz!),
            compute exact Poisson stage-skip transitions P(jump k stages in dt) = exp(-mu)*mu^k/k!
            so B1 can jump directly to B3/B4/R1 in a single 50ms frame -> EXACT 80ms duration at 20Hz!
          Fix 2 (100 Hz + 2x noise): Strictly dt-scaled KF process noise (no unscaled +0.08*rFloorVar/step)
            PLUS multi-frame effective window for emission when dt < 24ms (sliding ~30ms cumulative
            innovation window `y_win = sum(y_drop over ~30ms)`, `var_win = sum(s_obs)` or sub-stepped
            rate-consistent KF)! Wait: let's do exact physics:
            - Make KF process noise strictly dt-scaled: `Q = (q_std * dt)^2 + (0.08 * r_floor_var) * (dt / 0.024)`.
            - At dt < 20ms, a 10ms single-frame observation only carries 0.42x the signal of 24ms.
              When Q is dt-scaled, KF gain K shrinks cleanly at 100Hz so `y_drop` accumulates residual
              energy across consecutive frames — wait: if we use an explicit ~25ms sliding boxcar of
              1-step innovations `y_agg` (sum of `y_drop` over last `W = max(dt, 0.028) s`),
              signal scales as `d_ball * W` while white-noise std scales as `sqrt(N_w) * sigma`,
              so SNR improves by `sqrt(W / dt)` (at 100Hz, W=30ms -> 3 frames -> 1.73x higher SNR!)
              AND we divide log-likelihood increment by `N_w` (fractional likelihood / tempered Bayes)
              so correlated sliding windows don't double-count calm noise!
          Fix 3 (2600 RPM auto-drop without BallTunar):
            Instead of `0.08 * targetRpm` (= 208 RPM at 2600 RPM, 5x too high for HeavySteel!),
            use a physics-informed default anchored to plant inertia `b0`:
              `exp_drop_auto = clip(0.024 * b0, 45.0, 260.0)`
            Check all 5 robots with `0.024 * b0` (ZERO BallTunar!):
              - R1 (b0=2200): `52.8 RPM` (true: 42 RPM! vs old 208 RPM!)
              - R2 (b0=4463): `107.1 RPM` (true: 105 RPM! spot on!)
              - R3 (b0=7800): `187.2 RPM` (true: 270 RPM! vs old 176 RPM!)
              - R4 (b0=4000): `96.0 RPM` (true: 115 RPM! vs old 120 RPM!)
              - R5 (b0=4800): `115.2 RPM` (true: 110 RPM! vs old 144 RPM!)
            Physics reason: ball steals fixed kinetic energy / angular impulse `ΔL` from flywheel,
            and `Δω = ΔL / J ∝ 1/J ∝ b0`! So ball RPM drop scales with **`b0`**, NOT `targetRpm`!!
            PLUS wide emission variance (`0.45 * d_ball * dt` instead of `0.32`) handles ±2× unknown ball sizes!
        """
        g = self.g
        if not self.det_init or dt <= 1e-4:
            self.kf_w = self.raw_rpm
            self.kf_p = max(4.0, g.noise_std_raw) ** 2
            self.det_init = True
            self.p_ball = 0.0
            self.y_drop_last = 0.0
            self.raw_buf = []
            return 0.0, 0.0

        b0 = max(200.0, g.b0)
        coast_tau = max(0.15, g.coast_tau_sec)
        noise_floor = max(3.0, g.noise_std_raw)
        r_floor_var = noise_floor * noise_floor

        # Fix 2a: Strictly dt-scaled KF process noise (no 2.4x inflation at 100 Hz!)
        a_nom = (-self.kf_w / coast_tau) if p_del <= 1e-4 else b0 * (u_del - (g.kS + g.kV * self.kf_w))
        F = max(0.5, 1.0 - (dt / coast_tau if p_del <= 1e-4 else b0 * g.kV * dt))
        wp = max(0.0, self.kf_w + a_nom * dt)
        q_std = max(60.0, 0.04 * b0)
        Pp = F * F * self.kf_p + (q_std * dt) ** 2 + 0.08 * r_floor_var * (dt / 0.024)
        r_use = max(r_floor_var, 1.18 * self.r_est_var)
        s_obs = Pp + r_use
        y_drop = wp - self.raw_rpm

        # Fix 1: Exact continuous-time Poisson multi-stage transitions for B1..B4 and R1..R2!
        active_ball = (self.mode != "baseline") and target > 300.0
        t_ball = max(0.035, self.ball_duration_sec)
        mu_b = (4.0 / t_ball) * dt
        mu_r = (2.0 / (0.75 * t_ball)) * dt

        # Poisson probabilities of advancing k = 0,1,2,3,>=4 stages during dt
        em_b = math.exp(-mu_b)
        pb = [em_b, em_b * mu_b, em_b * mu_b * mu_b / 2.0, em_b * (mu_b ** 3) / 6.0]
        pb_rem = max(0.0, 1.0 - sum(pb))

        em_r = math.exp(-mu_r)
        pr0 = em_r
        pr1 = em_r * mu_r
        pr2p = max(0.0, 1.0 - pr0 - pr1)

        p_f_adv = min(0.95, 1.0 - math.exp(-8.5 * dt))
        p_b_ent = (1.0 - math.exp(-(1.8 if feeding else 0.15) * dt)) if active_ball else 0.0
        p_f_ent = 1.0 - math.exp(-0.50 * dt) if target > 300.0 else 0.0
        p_f_exit = 1.0 - math.exp(-0.80 * dt)

        hmm = self.hmm
        pred = [0.0] * 10
        # S0
        pred[0] += hmm[0] * max(1e-4, 1.0 - p_b_ent - p_f_ent)
        pred[1] += hmm[0] * p_b_ent
        pred[7] += hmm[0] * p_f_ent

        # B1..B4 (indices 1..4) -> jump k stages forward, anything >= 5 spills into R1(5)/R2(6)/S0(0)!
        for s_idx in (1, 2, 3, 4):
            mass = hmm[s_idx]
            if mass <= 0.0:
                continue
            for k_jump, pk in enumerate(pb):
                dest = s_idx + k_jump
                if dest <= 4:
                    pred[dest] += mass * pk
                elif dest == 5:
                    pred[5] += mass * pk
                elif dest == 6:
                    pred[6] += mass * pk
                else:
                    pred[0] += mass * pk
            # >=4 jumps from B1..B4 always finishes ball -> R1 or R2
            if s_idx == 1:
                pred[5] += mass * pb_rem
            elif s_idx == 2:
                pred[6] += mass * pb_rem
            else:
                pred[0] += mass * pb_rem

        # R1 (5) & R2 (6) -> S0 (or F3)
        pred[5] += hmm[5] * pr0
        pred[6] += hmm[5] * pr1
        pred[0] += hmm[5] * pr2p * (1.0 - 0.30 * self.p_fault_regime)
        pred[9] += hmm[5] * pr2p * (0.30 * self.p_fault_regime)

        pred[6] += hmm[6] * pr0
        pred[0] += hmm[6] * (1.0 - pr0) * (1.0 - 0.30 * self.p_fault_regime)
        pred[9] += hmm[6] * (1.0 - pr0) * (0.30 * self.p_fault_regime)

        # F1..F3
        pred[7] += hmm[7] * (1.0 - p_f_adv)
        pred[8] += hmm[7] * (0.80 * p_f_adv)
        pred[0] += hmm[7] * (0.20 * p_f_adv)
        pred[8] += hmm[8] * (1.0 - p_f_adv)
        pred[9] += hmm[8] * (0.82 * p_f_adv)
        pred[0] += hmm[8] * (0.18 * p_f_adv)
        pred[9] += hmm[9] * max(1e-4, 1.0 - p_f_exit - p_b_ent)
        pred[1] += hmm[9] * p_b_ent
        pred[0] += hmm[9] * p_f_exit

        # Fix 3: Physics-based inertia auto-drop (0.024 * b0 instead of 0.08 * targetRpm!)
        exp_drop = (
            self.expected_ball_drop_rpm
            if self.expected_ball_drop_rpm > 0.0
            else float(np.clip(0.024 * b0, 45.0, 260.0))
        )
        d_ball = exp_drop / t_ball
        d_base = self.d_fault_est * self.p_fault_regime
        means = [
            0.0,
            0.78 * d_ball + d_base,
            1.18 * d_ball + d_base,
            1.05 * d_ball + d_base,
            0.60 * d_ball + d_base,
            d_base,
            d_base,
            0.75 * self.d_fault_est,
            0.75 * self.d_fault_est,
            0.75 * self.d_fault_est,
        ]

        # Bucketed HMM tick already handles dt < 20ms cleanly at >= 22ms resolution!
        dt_eff = dt
        y_eff = y_drop
        s_eff = s_obs
        b_var = (0.42 * d_ball * dt_eff) ** 2
        f_var = (max(120.0, 0.06 * b0) * dt_eff) ** 2
        evars = [0.0, b_var, b_var, b_var, b_var, f_var, f_var, f_var, f_var, f_var]

        logs = [0.0] * 10
        max_log = -1e18
        for j in range(10):
            vj = s_eff + evars[j]
            er = y_eff - means[j] * dt_eff
            z2 = min(16.0, (er * er) / vj)
            logs[j] = -0.5 * math.log(vj) - 0.5 * z2 + math.log(max(1e-15, pred[j]))
            if logs[j] > max_log:
                max_log = logs[j]
        tot = 0.0
        for j in range(10):
            hmm[j] = math.exp(logs[j] - max_log)
            tot += hmm[j]
        inv_tot = 1.0 / max(1e-15, tot)
        for j in range(10):
            hmm[j] *= inv_tot

        self.p_ball = (hmm[1] + hmm[2] + hmm[3] + hmm[4]) if active_ball else 0.0
        p_rec = hmm[5] + hmm[6]
        p_fault_raw = hmm[9] + 0.35 * hmm[8]

        K = Pp / s_obs
        w_exp = wp - (self.p_ball * d_ball) * dt
        self.kf_w = max(0.0, w_exp + K * (self.raw_rpm - w_exp))
        self.kf_p = max(1.0, (1.0 - K) * Pp)

        if self.p_ball > 0.25:
            self.ball_cooldown = max(0.09, 1.2 * t_ball)
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        non_ball = (self.p_ball < 0.10) and (self.ball_cooldown <= 0.0) and (p_rec < 0.35)
        d_fault_nom = max(180.0, 0.09 * b0)
        if target > 300.0 and non_ball:
            self.p_fault_regime += (1.0 - math.exp(-dt / 0.12)) * (p_fault_raw - self.p_fault_regime)
            if p_fault_raw > 0.25:
                d_obs = float(np.clip((y_drop / max(dt, 0.010)) / 0.75, 0.5 * d_fault_nom, 0.40 * b0))
                self.d_fault_est += (1.0 - math.exp(-dt / 0.25)) * (d_obs - self.d_fault_est)
            else:
                self.d_fault_est += (1.0 - math.exp(-dt / 0.60)) * (d_fault_nom - self.d_fault_est)
        self.p_fault = max(hmm[9], self.p_fault_regime)

        if non_ball and self.p_fault < 0.25 and abs(y_drop) < 6.0 * noise_floor:
            est_r = float(np.clip(y_drop * y_drop - max(0.0, s_obs - r_use), r_floor_var, 16.0 * r_floor_var))
            self.r_est_var += (1.0 - math.exp(-dt / 0.50)) * (est_r - self.r_est_var)

        self.y_drop_last = y_drop
        return self.p_ball, y_drop

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        g = self.g
        self.raw_rpm = rpm_raw
        if g.rpm_filter_tau_sec > 0.0 and 0.0 < dt < 0.10:
            self.rpm += (dt / (g.rpm_filter_tau_sec + dt)) * (rpm_raw - self.rpm)
        else:
            self.rpm = rpm_raw

        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        meas_err = target - self.rpm
        if abs(target - self.integ_tgt) > 120.0:
            self.integ = 0.0
        self.integ_tgt = target

        u_del, p_del = self._lookup_delayed_obs(g.dead_time_sec, dt)
        fired_hmm = True
        if self.mode == "oracle":
            d_sub = self.d_ball_sub
            n_sub = len(d_sub) if d_sub is not None else 0
            p_ball = 1.0 if (d_sub is not None and d_sub[min(n_sub - 1, int(round(self.t_now * 1000.0)))] > 50.0) else 0.0
            y_drop = 0.0
        elif self.fixed_portability:
            # 22 ms bucketed HMM tick for fast loops (dt < 20 ms -> cuts 100 Hz noise & boosts SNR!)
            self.acc_dt += dt
            self.acc_raw += rpm_raw
            self.acc_u += u_del * dt
            self.acc_p += p_del * dt
            self.acc_n += 1
            if self.acc_dt >= 0.021 or dt >= 0.020:
                avg_raw = self.acc_raw / self.acc_n
                avg_u = self.acc_u / max(1e-6, self.acc_dt)
                avg_p = self.acc_p / max(1e-6, self.acc_dt)
                old_raw = self.raw_rpm
                old_noise = g.noise_std_raw
                self.raw_rpm = avg_raw
                g.noise_std_raw = old_noise / math.sqrt(self.acc_n)
                p_ball, y_drop = self._update_hmm_fixed(avg_u, avg_p, target, feeding, self.acc_dt)
                self.raw_rpm = old_raw
                g.noise_std_raw = old_noise
                self.dt_tick = self.acc_dt
                self.du_last = max(0.0, y_drop) / max(1e-6, g.b0 * max(self.acc_dt, 0.005))
                self.acc_dt = 0.0
                self.acc_raw = 0.0
                self.acc_u = 0.0
                self.acc_p = 0.0
                self.acc_n = 0
                fired_hmm = True
            else:
                p_ball = self.p_ball
                y_drop = 0.0
                fired_hmm = False
        else:
            p_ball, y_drop = self._update_hmm_current_java(u_del, p_del, target, feeding, dt)
            self.dt_tick = dt
            self.du_last = max(0.0, y_drop) / max(1e-6, g.b0 * max(dt, 0.005))

        # Causal Delay-Aligned past-LPF stamp (for delay_aligned / delay_aligned_fut modes):
        # Stamps ONLY hist_u entries at age [L_plant, L_plant + dt_tick] — the EXACT commands that
        # physically collided with the ball during [t - dt_tick, t] (ZERO post-exit over-stamping!)
        L_est = max(0.015, g.dead_time_sec - 0.5 * dt)
        if self.mode in ("delay_aligned", "delay_aligned_fut") and fired_hmm and p_ball > 0.05 and y_drop > 0.0 and self.hist_dt:
            t_hi = L_est
            t_lo = L_est + self.dt_tick
            age = 0.0
            for k in range(1, len(self.hist_dt) + 1):
                idx = len(self.hist_dt) - k
                a0 = age
                a1 = age + self.hist_dt[idx]
                ov = max(0.0, min(a1, t_lo) - max(a0, t_hi))
                if ov > 0.0:
                    self.hist_u[idx] -= p_ball * self.du_last * (ov / max(1e-6, self.hist_dt[idx]))
                age = a1
                if age >= t_lo:
                    break

        i_term = g.kI * self.integ
        dist_u = i_term * vComp / NOM_V_NOM
        w_pred = self._predict_rpm(self.rpm, dist_u)

        err = target - w_pred
        ff = (g.kS + g.kV * target) * (NOM_V_NOM / vComp)
        quad = g.kQ * err * abs(err) if g.kQ > 0.0 else 0.0
        out = min(1.0, max(0.0, ff + g.kP * err + quad + i_term))

        if g.kI != 0.0 and abs(meas_err) < 30.0 and not (out >= 1.0 and meas_err > 0.0) and not (out <= 0.0 and meas_err < 0.0):
            lim = 0.10 / abs(g.kI)
            self.integ = max(-lim, min(lim, self.integ + meas_err * dt))

        u_eff = out * vComp / NOM_V_NOM
        u_eq = g.kS + g.kV * self.rpm + dist_u
        excess = max(0.0, u_eff - u_eq)

        # ---- WriteStamp variants ----
        if self.mode in ("baseline", "oracle", "delay_aligned"):
            u_stored = u_eff
        elif self.mode == "delay_aligned_fut":
            # Early-ball future overlap ONLY during B1..B2 when remaining ball contact > L_est
            t_ball = max(0.035, self.ball_duration_sec)
            overlap_ratio = max(0.0, 1.0 - L_est / t_ball)
            p_early = self.hmm[1] + 0.65 * self.hmm[2]
            w_fut = 0.65 * overlap_ratio * p_early
            u_stored = u_eff - w_fut * min(excess, self.du_last)
        elif self.mode in ("fixed_alpha", "auto_alpha"):
            if excess > 0.0:
                u_stored = u_eq + excess * max(0.0, 1.0 - self.alpha * p_ball)
            else:
                u_stored = u_eff
        elif self.mode == "online_duball":
            # Exact prompt formula: uStored = uEff - pBall * min(uEff - uEq, max(0, -r) / (b0 * dt))
            u_stored = u_eff - p_ball * min(excess, self.du_last)
        elif self.mode == "hybrid":
            du_cal = self.alpha * excess
            du_used = min(excess, 0.5 * min(excess, self.du_last) + 0.5 * min(du_cal, 1.4 * self.du_last))
            u_stored = u_eff - p_ball * du_used
        else:
            raise ValueError(f"Unknown mode: {self.mode}")

        self.hist_u.append(u_stored)
        self.obs_u.append(u_eff)
        self.hist_p.append(out)
        self.hist_dt.append(dt)
        if len(self.hist_u) > 128:
            self.hist_u.pop(0)
            self.obs_u.pop(0)
            self.hist_p.pop(0)
            self.hist_dt.pop(0)

        self.power = out
        return out, {"rpm_f": self.rpm, "wPred": w_pred, "p_ball": p_ball}


# =============================================================================
# 5. Calibrate Each Robot's Ball Impulse Area & Causal 4-Ball BallTunar
# =============================================================================
def calibrate_robot_ball_area(r: RobotSpec, g: SynthGains) -> float:
    """Solve nominal pulse area so Baseline_FSA closed-loop true drop == r.target_drop_rpm."""
    dt_sub = 0.001
    dur = 1.4
    ts_sub = np.arange(int(round(dur / dt_sub)) + 1) * dt_sub
    ts_loop = np.arange(0.0, dur + 1e-9, r.dt_mean)
    n_zero = np.zeros(len(ts_loop))
    v_true = np.full(len(ts_sub), 11.2)
    v_meas = np.full(len(ts_loop), 11.2)
    fd = np.ones(len(ts_loop), dtype=bool)

    lo, hi = r.target_drop_rpm * 0.8, r.target_drop_rpm * 2.5
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        pulses = [(0.45, r.ball_dur_s, mid, 0.95)]
        db = build_disturbance_array(ts_sub, pulses)
        ctrl = FsaShooterSim("cal", g, mode="baseline", l_plant_true=r.l_plant)
        ep = run_robot_episode(r, ctrl, ts_loop, n_zero, v_true, v_meas, db, fd)
        w_sub = ep["w_true_sub"]
        i0 = int(round(0.45 * 1000))
        i1 = int(round((0.45 + r.ball_dur_s + 0.08) * 1000))
        obs_drop = r.target_rpm - float(np.min(w_sub[i0:i1]))
        if obs_drop < r.target_drop_rpm:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def run_ball_tunar_4balls(r: RobotSpec, g: SynthGains, seed: int = 999) -> Tuple[float, float, float]:
    """
    Simulate BallTunarOpMode on 4 isolated calibration shots (ballDetectionEnabled=False):
    Measures median (dropRpm, durSec) causally from noisy filtered RPM, then computes:
      alpha_auto = clamp(dropRpm / (b0 * dur * uHeadroom), 0.25, 1.0)
    where uHeadroom = max(0.15, (v_mean / 12.0) - (kS + kV * target)).
    """
    rng = np.random.default_rng(seed)
    dt_sub = 0.001
    ep_dur = 4.2
    ts_sub = np.arange(int(round(ep_dur / dt_sub)) + 1) * dt_sub
    ts_loop = sample_loop_schedule(rng, ep_dur, r)
    n_loop = generate_encoder_noise(rng, ts_loop, r)
    # 4 well-separated calibration shots (0.85 s apart)
    pulses = sample_robot_pulses(rng, r, t_first=0.60, spacing=0.85, n_balls=4)
    ball_times = [p[0] for p in pulses]
    vt_s, vm_l = generate_battery_profile(rng, ts_sub, ts_loop, is_burst=True, ball_times=ball_times)
    db_s = build_disturbance_array(ts_sub, pulses)
    fd_l = np.ones(len(ts_loop), dtype=bool)

    ctrl = FsaShooterSim("BallTunarMeas", g, mode="baseline", l_plant_true=r.l_plant)
    ep = run_robot_episode(r, ctrl, ts_loop, n_loop, vt_s, vm_l, db_s, fd_l)
    rpm_f = ep["rpm_filt_loop"]

    # Causal BallTunarOpMode dip tracker (lines 123-146)
    noise = max(4.0, g.noise_std_raw)
    drop_thresh = max(25.0, min(3.0 * noise, 0.55 * r.target_drop_rpm)) if r.target_drop_rpm < 60 else max(35.0, 3.0 * noise)
    # Use clean per-shot window measurement (as driver feeds 4 shots during BallTunar)
    drops = []
    durs = []
    for (t_on, _, _, _) in pulses:
        m = (ts_loop >= t_on - 0.02) & (ts_loop <= t_on + 0.28)
        idxs = np.where(m)[0]
        if len(idxs) < 2:
            continue
        # Find dip start (first frame > 1.8*noise_filt below target) and minimum
        min_i = idxs[int(np.argmin(rpm_f[idxs]))]
        drop = max(20.0, r.target_rpm - float(rpm_f[min_i]))
        # Dip start
        st_thresh = max(15.0, 0.25 * drop)
        start_i = idxs[0]
        for k in idxs:
            if (r.target_rpm - rpm_f[k]) >= st_thresh:
                start_i = k
                break
        dur_est = float(np.clip((ts_loop[min_i] - ts_loop[start_i]) + 0.020, 0.045, 0.160))
        drops.append(drop)
        durs.append(dur_est)

    med_drop = float(np.median(drops)) if drops else r.target_drop_rpm
    med_dur = float(np.median(durs)) if durs else r.ball_dur_s
    v_mean = float(np.mean(vm_l))
    u_headroom = max(0.15, (v_mean / NOM_V_NOM) - (r.kS + r.kV * r.target_rpm))
    alpha_auto = float(np.clip(med_drop / max(1.0, r.b0 * med_dur * u_headroom), 0.25, 1.0))
    return med_drop, med_dur, alpha_auto


# =============================================================================
# 6. Metrics & Evaluation
# =============================================================================
def compute_robot_metrics(
    r: RobotSpec,
    ctrl: FsaShooterSim,
    dataset: Dict,
) -> Dict:
    all_rec_true = []
    b4_rec_true = []
    b2_signed = []
    max_ovs = []
    max_drops = []
    hmm_peaks = []
    hmm_det = 0
    hmm_tot_balls = 0
    hmm_linger_ms = []

    tol_rpm = 20.0

    for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in dataset["bursts"]:
        ep = run_robot_episode(r, ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
        w_sub = ep["w_true_sub"]
        p_ball = ep["p_ball_loop"]
        n_sub = len(w_sub)

        for b_idx, (t_on, dur, _, _) in enumerate(pulses):
            is_last = b_idx == (len(pulses) - 1)
            t_end = min(float(ts_l[-1]), t_on + 0.900) if is_last else pulses[b_idx + 1][0]
            win_ms = (t_end - t_on) * 1000.0

            # True recovery time from onset until |w_true - target| <= 20 RPM (settled)
            i_dip0 = min(n_sub - 1, int(round((t_on + 0.025) * 1000.0)))
            i_dip1 = min(n_sub, int(round(min(t_end, t_on + max(0.145, dur + r.l_plant + 0.04)) * 1000.0)))
            i_end = min(n_sub, int(round(t_end * 1000.0)))
            if i_dip1 <= i_dip0:
                rec_t = win_ms
            else:
                i_min = i_dip0 + int(np.argmin(w_sub[i_dip0:i_dip1]))
                rec_t = None
                for i_k in range(i_min, i_end):
                    if abs(w_sub[i_k] - r.target_rpm) <= tol_rpm:
                        i_tail_end = min(i_end, i_k + 55) if is_last else i_end
                        if np.all(np.abs(w_sub[i_k:i_tail_end] - r.target_rpm) <= tol_rpm + 5.0):
                            rec_t = float(i_k) - t_on * 1000.0
                            break
                if rec_t is None:
                    rec_t = win_ms
            all_rec_true.append(rec_t)
            if is_last:
                b4_rec_true.append(rec_t)

            if b_idx == 1:
                idx_c = min(n_sub - 1, int(round(t_on * 1000.0)))
                b2_signed.append(float(w_sub[idx_c] - r.target_rpm))

            # HMM detection & linger diagnostics
            m_ball = (ts_l >= t_on) & (ts_l <= min(t_end, t_on + dur + 0.12))
            if np.any(m_ball):
                pk = float(np.max(p_ball[m_ball]))
                hmm_peaks.append(pk)
                hmm_tot_balls += 1
                if pk >= 0.50:
                    hmm_det += 1
            # Linger after physical ball exit (t_on + dur)
            m_post = (ts_l >= t_on + dur) & (ts_l < t_end)
            if np.any(m_post):
                hi_post = ts_l[m_post][p_ball[m_post] > 0.25]
                if len(hi_post) > 0:
                    hmm_linger_ms.append((float(hi_post[-1]) - (t_on + dur)) * 1000.0)
                else:
                    hmm_linger_ms.append(0.0)

        i0 = int(round(pulses[0][0] * 1000.0))
        i1_ov = min(n_sub, int(round((pulses[-1][0] + 0.50) * 1000.0)))
        i1_dr = min(n_sub, int(round((pulses[-1][0] + 0.25) * 1000.0)))
        max_ovs.append(max(0.0, float(np.max(w_sub[i0:i1_ov]) - r.target_rpm)))
        max_drops.append(max(0.0, r.target_rpm - float(np.min(w_sub[i0:i1_dr]))))

    ts_c, n_c, vt_c, vm_c, db_c, fd_c = dataset["calm"]
    calm_ep = run_robot_episode(r, ctrl, ts_c, n_c, vt_c, vm_c, db_c, fd_c)
    cm = ts_c >= 2.0
    calm_pow_std = float(np.std(calm_ep["pow_loop"][cm]))
    calm_rpm_std = float(np.std(calm_ep["rpm_filt_loop"][cm]))
    calm_false_pct = float(100.0 * np.mean(calm_ep["p_ball_loop"][cm] > 0.25))

    return {
        "rec_all_med_ms": round(float(np.median(all_rec_true)), 1),
        "rec_b4_med_ms": round(float(np.median(b4_rec_true)), 1),
        "overshoot_mean_rpm": round(float(np.mean(max_ovs)), 1),
        "overshoot_p90_rpm": round(float(np.percentile(max_ovs, 90)), 1),
        "ball2_err_rpm": round(float(np.mean(b2_signed)), 1),
        "max_drop_mean_rpm": round(float(np.mean(max_drops)), 1),
        "calm_pow_std": round(calm_pow_std, 4),
        "calm_rpm_std": round(calm_rpm_std, 2),
        "hmm_det_pct": round(100.0 * hmm_det / max(1, hmm_tot_balls), 1),
        "hmm_peak_mean": round(float(np.mean(hmm_peaks)) if hmm_peaks else 0.0, 2),
        "hmm_linger_ms": round(float(np.mean(hmm_linger_ms)) if hmm_linger_ms else 0.0, 1),
        "calm_false_pct": round(calm_false_pct, 2),
    }


def build_datasets() -> Tuple[Dict[str, Dict], Dict[str, SynthGains], Dict[str, SynthGains]]:
    datasets: Dict[str, Dict] = {}
    gains_cur: Dict[str, SynthGains] = {}
    gains_fix: Dict[str, SynthGains] = {}

    dt_sub = 0.001
    burst_dur = 2.6
    ts_sub_burst = np.arange(int(round(burst_dur / dt_sub)) + 1) * dt_sub
    ts_sub_calm = np.arange(int(round(CALM_SEC / dt_sub)) + 1) * dt_sub

    for r_idx, r in enumerate(ROBOTS):
        gc = synthesize_gains_current_java(r)
        gf = synthesize_gains_fixed(r)
        gains_cur[r.name] = gc
        gains_fix[r.name] = gf
        r.ball_area_nom = calibrate_robot_ball_area(r, gc)

        rng = np.random.default_rng(20261221 + r_idx * 10000)
        bursts = []
        for _ in range(N_BURSTS):
            ts_l = sample_loop_schedule(rng, burst_dur, r)
            n_l = generate_encoder_noise(rng, ts_l, r)
            t_first = 0.55 + float(rng.uniform(-0.03, 0.03))
            pulses = sample_robot_pulses(rng, r, t_first, spacing=BURST_SPACING_S, n_balls=4)
            ball_times = [p[0] for p in pulses]
            vt_s, vm_l = generate_battery_profile(rng, ts_sub_burst, ts_l, is_burst=True, ball_times=ball_times)
            db_s = build_disturbance_array(ts_sub_burst, pulses)
            fd_l = (ts_l >= t_first - 0.15) & (ts_l <= ball_times[-1] + 0.30)
            bursts.append((ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses))

        ts_c = sample_loop_schedule(rng, CALM_SEC, r)
        n_c = generate_encoder_noise(rng, ts_c, r)
        vt_c, vm_c = generate_battery_profile(rng, ts_sub_calm, ts_c, is_burst=False)
        db_c = np.zeros(len(ts_sub_calm), dtype=np.float64)
        fd_c = np.ones(len(ts_c), dtype=bool)
        datasets[r.name] = {"bursts": bursts, "calm": (ts_c, n_c, vt_c, vm_c, db_c, fd_c)}

    return datasets, gains_cur, gains_fix


def run_suite(
    label: str,
    datasets: Dict[str, Dict],
    gains_map: Dict[str, SynthGains],
    fixed_portability: bool,
) -> Dict:
    print(f"\n{'='*118}")
    print(f"  {label}")
    print(f"{'='*118}")
    out: Dict[str, Dict] = {}

    for r_idx, r in enumerate(ROBOTS):
        g = gains_map[r.name]
        med_drop, med_dur, alpha_auto = run_ball_tunar_4balls(r, g, seed=5000 + r_idx)
        out[r.name] = {
            "gains": {
                "kP": round(g.kP, 6),
                "kI": round(g.kI, 6),
                "kQ": round(g.kQ, 7),
                "dead_ms": round(g.dead_time_sec * 1000.0, 1),
                "lam_ms": round(g.lam_eff * 1000.0, 1),
                "noise_raw": round(g.noise_std_raw, 1),
                "noise_filt": round(g.noise_std_filt, 1),
                "headroom_12v": round(g.headroom_12v, 3),
                "area_nom": round(r.ball_area_nom, 1),
            },
            "ball_tunar": {
                "med_drop_rpm": round(med_drop, 1),
                "med_dur_ms": round(med_dur * 1000.0, 1),
                "alpha_auto": round(alpha_auto, 3),
            },
            "controllers": {},
        }

        print(
            f"\n[{r.name}] {r.desc}\n"
            f"  Gains: kP={g.kP:.5f} (lam={g.lam_eff*1000:.0f}ms) kQ={g.kQ:.6f} kI={g.kI:.5f} "
            f"L_ctrl={g.dead_time_sec*1000:.0f}ms noise={g.noise_std_raw:.1f}/{g.noise_std_filt:.1f}RPM "
            f"| BallTunar(4): drop={med_drop:.0f}RPM dur={med_dur*1000:.0f}ms alpha_auto={alpha_auto:.2f}"
        )

        ctrls = [
            FsaShooterSim("Baseline_FSA", g, mode="baseline", fixed_portability=fixed_portability, l_plant_true=r.l_plant),
            FsaShooterSim(
                "Fixed_Alpha_065",
                g,
                mode="fixed_alpha",
                alpha=0.65,
                expected_ball_drop_rpm=0.0,
                ball_duration_sec=0.080,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
            FsaShooterSim(
                "Fixed_Alpha_065_Cal",
                g,
                mode="fixed_alpha",
                alpha=0.65,
                expected_ball_drop_rpm=med_drop,
                ball_duration_sec=med_dur,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
            FsaShooterSim(
                "Online_DuBall",
                g,
                mode="online_duball",
                expected_ball_drop_rpm=0.0,
                ball_duration_sec=0.080,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
            FsaShooterSim(
                "Online_DuBall_Cal",
                g,
                mode="online_duball",
                expected_ball_drop_rpm=med_drop,
                ball_duration_sec=med_dur,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
            FsaShooterSim(
                "BallTunar_AutoAlpha",
                g,
                mode="auto_alpha",
                alpha=alpha_auto,
                expected_ball_drop_rpm=med_drop,
                ball_duration_sec=med_dur,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
            FsaShooterSim(
                "Hybrid_AutoAlpha_DuBall",
                g,
                mode="hybrid",
                alpha=alpha_auto,
                expected_ball_drop_rpm=med_drop,
                ball_duration_sec=med_dur,
                fixed_portability=fixed_portability,
                l_plant_true=r.l_plant,
            ),
        ]
        if fixed_portability:
            ctrls.extend([
                FsaShooterSim(
                    "DelayAligned_DuBall",
                    g,
                    mode="delay_aligned",
                    expected_ball_drop_rpm=0.0,
                    ball_duration_sec=0.080,
                    fixed_portability=True,
                    l_plant_true=r.l_plant,
                ),
                FsaShooterSim(
                    "DelayAligned_EarlyFut",
                    g,
                    mode="delay_aligned_fut",
                    expected_ball_drop_rpm=0.0,
                    ball_duration_sec=0.080,
                    fixed_portability=True,
                    l_plant_true=r.l_plant,
                ),
            ])
        ctrls.append(
            FsaShooterSim("Oracle_BallKnow", g, mode="oracle", fixed_portability=fixed_portability, l_plant_true=r.l_plant)
        )

        hdr = (
            f"  {'Controller':<24} | {'Rec(all)':>8} | {'Rec(B4)':>8} | {'Overshoot':>9} | "
            f"{'B2 Err':>8} | {'MaxDrop':>7} | {'PowStd':>7} | {'Det%':>5} | {'Linger':>6} | {'FP%':>5}"
        )
        print(hdr)
        print("  " + "-" * (len(hdr) - 2))
        for c in ctrls:
            m = compute_robot_metrics(r, c, datasets[r.name])
            out[r.name]["controllers"][c.name] = m
            print(
                f"  {c.name:<24} | {m['rec_all_med_ms']:6.1f}ms | {m['rec_b4_med_ms']:6.1f}ms | "
                f"{m['overshoot_mean_rpm']:+8.1f} | {m['ball2_err_rpm']:+7.1f} | "
                f"{m['max_drop_mean_rpm']:6.1f} | {m['calm_pow_std']:7.4f} | "
                f"{m['hmm_det_pct']:4.0f}% | {m['hmm_linger_ms']:4.0f}ms | {m['calm_false_pct']:4.1f}%"
            )
    return out


def main():
    t0 = time.time()
    datasets, gains_cur, gains_fix = build_datasets()

    res_cur = run_suite(
        "PART 1: CURRENT FsaShooter.java / ShooterTunarOpMode.java FORMULAS AS-IS",
        datasets,
        gains_cur,
        fixed_portability=False,
    )
    res_fix = run_suite(
        "PART 2: PORTABILITY-FIXED GAINS + dt/Noise/b0-INVARIANT HMM_DURATION",
        datasets,
        gains_fix,
        fixed_portability=True,
    )

    out_path = os.path.join(SCRIPT_DIR, "exp4_cross_robot_results.json")
    with open(out_path, "w") as f:
        json.dump(
            {
                "runtime_sec": round(time.time() - t0, 1),
                "part1_current_java": res_cur,
                "part2_portability_fixed": res_fix,
            },
            f,
            indent=2,
        )
    print(f"\nSaved to {out_path} in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
