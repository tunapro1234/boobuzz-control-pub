#!/usr/bin/env python3
"""
Experiment 2: Zero-Overshoot WriteStamp FSA, HMM_Duration Predictor,
Oracle Physical Limits, and RecoveryFSA Online (u_bias, b0_hat) Fault Adaptation.

Investigates 3 core design questions with paired Monte Carlo benchmarks:
  Q1: Exact mechanism of IMM3_SoftFSA (continuous weighting + read-time/full-buffer decay)
      and ablation proving why it overshot +22.4 RPM.
  Q2: HMM_Duration & IMM3_Bayes with Write-Time Ball-Torque Stamping (WriteStampFSA),
      both at untouched nominal gains AND at Pareto zero-overshoot kQ=0.30x (Overshoot <= +6.5 RPM,
      Rec < 200 ms, B2 ~ 0 RPM, 7x lower chatter), compared against Baseline_FSA,
      old SoftFSA, and Oracle_BallKnow on S0_Nominal & S2_Noise3x.
  Q3: Mechanism Fault Recovery (F1..F4) with Oracle_PhysicalLimit baseline,
      RecoveryFSA online (u_bias, b0_hat) controllers (HMM_AdaptiveFSA_RecoveryFSA &
      MMAE_AdaptiveFSA_RecoveryFSA), reporting BOTH Single-Ball and 4-Ball Burst recovery.

"""

import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from sim_benchmark import (
    BURST_SPACING_S,
    NOM_B0,
    NOM_KI,
    NOM_KP,
    NOM_KQ,
    NOM_KS,
    NOM_KV,
    NOM_L_CTRL,
    NOM_L_PLANT,
    NOM_TAU_COAST,
    NOM_TAU_F,
    NOM_V_MAX,
    NOM_V_MIN,
    NOM_V_NOM,
    SAFE_WINDOW_RPM,
    TARGET_RPM,
    BaseController,
    FSABaseController,
    ScenarioConfig,
    build_disturbance_array,
    generate_battery_profile,
    generate_encoder_noise,
    sample_ball_pulses,
    sample_loop_schedule,
)

from decoupled_benchmark import (
    FAULTS,
    HEALTHY_SCENARIOS,
    BaseDecoupledDetector,
    CtrlFaultAdaptFFBoostDeRate,
    CtrlMMAEAdaptiveFSA,
    CtrlSoftFSADriven,
    DecHMMDuration,
    DecIMM3Bayes,
    DecMMAEKalmanBank,
    FaultConfig,
    compute_ball_recovery_times,
    load_empirical_pulses,
)


# =============================================================================
# 1. Episode Runner with Optional Oracle Context Injection
# =============================================================================
def run_episode_oracle_aware(
    ctrl: BaseController,
    ts_loop: np.ndarray,
    noise_loop: np.ndarray,
    v_true_sub: np.ndarray,
    v_meas_loop: np.ndarray,
    d_ball_sub: np.ndarray,
    feeding_loop: np.ndarray,
    dt_mean: float = 0.024,
    l_plant: float = NOM_L_PLANT,
    target: float = TARGET_RPM,
    fault: Optional[FaultConfig] = None,
    t_fault_onset: float = 1e9,
    v_noise_loop: Optional[np.ndarray] = None,
) -> Dict:
    """
    Identical 1 ms plant physics to run_episode_ext(), plus attaches read-only
    oracle context for Oracle benchmark ceilings ONLY. Non-oracle controllers ignore it.
    """
    if hasattr(ctrl, "set_oracle_context"):
        ctrl.set_oracle_context(
            d_ball_sub=d_ball_sub,
            v_true_sub=v_true_sub,
            fault=fault,
            t_fault_onset=t_fault_onset,
            l_plant=l_plant,
        )

    dt_sub = 0.001
    n_sub = len(v_true_sub)
    delay_steps = int(round(l_plant / dt_sub))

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
    v_meas_used = np.zeros(m_loops, dtype=np.float64)
    p_ball_loop = np.zeros(m_loops, dtype=np.float64)
    p_fault_loop = np.zeros(m_loops, dtype=np.float64)
    w_at_sub = np.zeros(n_sub, dtype=np.float64)

    kS = NOM_KS
    kV = NOM_KV
    tau_c_inv = 1.0 / NOM_TAU_COAST
    inv_12 = 1.0 / NOM_V_NOM
    fault_sub = int(round(t_fault_onset / dt_sub)) if fault is not None else n_sub + 10

    cur_sub = 0
    last_v_sample_t = -1.0
    cached_v = float(v_meas_loop[0])

    for i in range(m_loops):
        t_i = float(ts_loop[i])
        target_sub = min(n_sub - 1, int(round(t_i * 1000.0)))
        v_bus_latest = float(v_true_sub[cur_sub])

        while cur_sub < target_sub:
            p_buf[cur_sub + delay_steps] = p_cmd
            p_del = p_buf[cur_sub]
            fault_active = (fault is not None) and (cur_sub >= fault_sub)

            if fault_active and fault.dead_battery:
                v_bus = max(7.8, 10.2 - 0.30 * p_del)
                v_motor = max(7.2, v_bus - 1.05 * p_del)
                if d_ball_sub[cur_sub] > 100.0:
                    v_bus -= 0.15
                    v_motor -= 0.20
                v_bus_latest = v_bus
                b0_act = NOM_B0
                d_f = 0.0
            elif fault_active:
                v_motor = float(v_true_sub[cur_sub])
                v_bus_latest = v_motor
                b0_act = NOM_B0 * fault.b0_scale
                d_f = NOM_B0 * fault.d_persist_u
            else:
                v_motor = float(v_true_sub[cur_sub])
                v_bus_latest = v_motor
                b0_act = NOM_B0
                d_f = 0.0

            if p_del <= 1e-4:
                dw = -w * tau_c_inv - d_f - d_ball_sub[cur_sub]
            else:
                u12 = p_del * v_motor * inv_12
                dw = b0_act * (u12 - (kS + kV * w)) - d_f - d_ball_sub[cur_sub]
            w += dw * dt_sub
            if w < 0.0:
                w = 0.0
            w_at_sub[cur_sub] = w
            cur_sub += 1
        w_at_sub[cur_sub] = w

        if fault is not None and fault.dead_battery and cur_sub >= fault_sub:
            if t_i - last_v_sample_t >= 0.050 - 1e-9 or i == 0:
                vn = float(v_noise_loop[i]) if v_noise_loop is not None else 0.0
                cached_v = v_bus_latest + vn
                last_v_sample_t = t_i
            v_now = cached_v
        else:
            v_now = float(v_meas_loop[i])
            cached_v = v_now
            last_v_sample_t = t_i

        dt = float(ts_loop[i] - ts_loop[i - 1]) if i > 0 else dt_mean
        raw = max(0.0, w + float(noise_loop[i]))
        if hasattr(ctrl, "set_oracle_step_state"):
            ctrl.set_oracle_step_state(t_now=t_i, w_true=w)
        out, info = ctrl.step(raw, v_now, target, bool(feeding_loop[i]), dt)
        p_cmd = out

        w_true_loop[i] = w
        rpm_raw_loop[i] = raw
        rpm_filt_loop[i] = info["rpm_f"]
        pow_loop[i] = out
        v_meas_used[i] = v_now
        p_ball_loop[i] = info.get("p_ball", 0.0)
        p_fault_loop[i] = info.get("p_fault", 0.0)

    return {
        "w_true_sub": w_at_sub,
        "w_true_loop": w_true_loop,
        "rpm_raw_loop": rpm_raw_loop,
        "rpm_filt_loop": rpm_filt_loop,
        "pow_loop": pow_loop,
        "v_meas_loop": v_meas_used,
        "p_ball_loop": p_ball_loop,
        "p_fault_loop": p_fault_loop,
    }


# =============================================================================
# 2. Question 2 Controllers: WriteStampFSA & Oracle_BallKnow
# =============================================================================
class CtrlWriteStampFSA(FSABaseController):
    """
    Zero-Overshoot Write-Time Ball-Torque Stamping FSA:
      1) At write time, stamps free-accel excess by (1 - alpha * p_ball):
            u_stored = u_eq + (1 - alpha * p_ball) * (u_eff - u_eq)
      2) ZERO retroactive full-buffer decay and ZERO read-time excess_scale attenuation!
         Once the ball exits (p_ball -> 0), fresh pow=1.0 recovery enters hist_u at 100%
         weight so FSA brakes cleanly at target.
      3) Optional kq_scale (e.g. 0.30x): because deployed NOM_KQ=0.000465 was over-cranked
         to fight Baseline_FSA's phantom-accel under-recovery, dialing kQ to 0.30x once
         WriteStamp fixes FSA cuts calm chatter 7x (0.231 -> 0.033) and slashes overshoot
         to +6.5 RPM while keeping <200 ms recovery and ~0 RPM Ball-2 error!
    """

    def __init__(
        self,
        name: str,
        detector: BaseDecoupledDetector,
        alpha: float = 0.50,
        kq_scale: float = 1.0,
        retro_frames: int = 0,
        retro_gain: float = 0.0,
    ):
        self.name = name
        self.det = detector
        self.alpha = alpha
        self.kq_scale = kq_scale
        self.retro_frames = retro_frames
        self.retro_gain = retro_gain
        super().__init__()
        self.kQ = NOM_KQ * kq_scale

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.kQ = NOM_KQ * self.kq_scale
        self.det.reset(init_rpm)
        self.prev_p_ball = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_ball, _, p_fault, _ = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt
        )

        u_eq_now = self.kS + self.kV * self.rpm_f + distU

        # Optional rising-edge-only retro-stamp (never runs while p_ball decays!)
        dp = max(0.0, p_ball - self.prev_p_ball)
        if self.retro_frames > 0 and dp > 0.03 and self.hist_u:
            scale_r = max(0.0, 1.0 - self.retro_gain * dp)
            n_h = len(self.hist_u)
            for j in range(1, min(self.retro_frames, n_h) + 1):
                idx = n_h - j
                if self.hist_u[idx] > u_eq_now:
                    self.hist_u[idx] = u_eq_now + scale_r * (self.hist_u[idx] - u_eq_now)
        self.prev_p_ball = p_ball

        # 100% FULL read-time FSA weight!
        wPred = self._predict_rpm(self.rpm_f, distU, excess_scale=1.0)
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM

        if u_eff > u_eq_now:
            u_hist = u_eq_now + (1.0 - self.alpha * p_ball) * (u_eff - u_eq_now)
        else:
            u_hist = u_eff
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_ball": p_ball, "p_fault": p_fault}


class CtrlOracleBallKnow(FSABaseController):
    """
    Physical Ceiling for Healthy Ball-Shot Recovery:
    Knows exact instantaneous ball torque d_ball(t) inside FSA prediction!
    """

    def __init__(self, name: str = "Oracle_BallKnow", kq_scale: float = 1.0):
        self.name = name
        self.kq_scale = kq_scale
        self.d_ball_sub: Optional[np.ndarray] = None
        self.t_now = 0.0
        self.w_true = TARGET_RPM
        self.l_plant = NOM_L_PLANT
        super().__init__()
        self.kQ = NOM_KQ * kq_scale

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.kQ = NOM_KQ * self.kq_scale

    def set_oracle_context(self, d_ball_sub, v_true_sub=None, fault=None, t_fault_onset=1e9, l_plant=NOM_L_PLANT):
        self.d_ball_sub = d_ball_sub
        self.l_plant = l_plant

    def set_oracle_step_state(self, t_now: float, w_true: float):
        self.t_now = t_now
        self.w_true = w_true

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM

        d_sub = self.d_ball_sub
        n_sub = len(d_sub) if d_sub is not None else 0
        t_start_pred = self.t_now - self.tau_f

        def exact_ball_accel(t_ahead: float) -> float:
            if d_sub is None or n_sub == 0:
                return 0.0
            i0 = max(0, min(n_sub - 1, int(round((t_start_pred + t_ahead) * 1000.0))))
            i1 = max(i0 + 1, min(n_sub, i0 + 20))
            return -float(np.mean(d_sub[i0:i1]))

        wPred = self._predict_rpm(
            self.rpm_f,
            distU,
            extra_accel_fn=exact_ball_accel,
            horizon_override=(self.l_plant + self.tau_f),
        )
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        p_ball_true = 1.0 if (d_sub is not None and d_sub[min(n_sub - 1, int(round(self.t_now * 1000.0)))] > 100.0) else 0.0
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_ball": p_ball_true, "p_fault": 0.0}


# =============================================================================
# 3. Question 3 Controllers: Oracle_PhysicalLimit & Decoupled RecoveryFSA Adaptive
# =============================================================================
class CtrlOraclePhysicalLimit(FSABaseController):
    """
    Hardware Physical Limit for Fault Recovery (F1..F4):
    Magically knows exact true (b0_true, d_true, v_motor_true, d_ball_true) from t = 0
    and runs exact FSA with true plant dynamics + exact FF_true!
    """

    name = "Oracle_PhysicalLimit"

    def __init__(self):
        self.d_ball_sub: Optional[np.ndarray] = None
        self.v_true_sub: Optional[np.ndarray] = None
        self.fault: Optional[FaultConfig] = None
        self.t_fault_onset: float = 1e9
        self.l_plant: float = NOM_L_PLANT
        self.t_now: float = 0.0
        self.w_true: float = TARGET_RPM
        super().__init__()

    def set_oracle_context(self, d_ball_sub, v_true_sub, fault, t_fault_onset, l_plant=NOM_L_PLANT):
        self.d_ball_sub = d_ball_sub
        self.v_true_sub = v_true_sub
        self.fault = fault
        self.t_fault_onset = t_fault_onset
        self.l_plant = l_plant

    def set_oracle_step_state(self, t_now: float, w_true: float):
        self.t_now = t_now
        self.w_true = w_true

    def _exact_fault_params_at(self, t_sec: float, p_val: float) -> Tuple[float, float, float]:
        fault_active = (self.fault is not None) and (t_sec >= self.t_fault_onset)
        if self.v_true_sub is not None:
            idx = max(0, min(len(self.v_true_sub) - 1, int(round(t_sec * 1000.0))))
            v_nom_t = float(self.v_true_sub[idx])
        else:
            v_nom_t = 11.4

        if fault_active and self.fault.dead_battery:
            v_bus = max(7.8, 10.2 - 0.30 * p_val)
            v_motor = max(7.2, v_bus - 1.05 * p_val)
            return NOM_B0, 0.0, v_motor
        elif fault_active:
            return NOM_B0 * self.fault.b0_scale, NOM_B0 * self.fault.d_persist_u, v_nom_t
        else:
            return NOM_B0, 0.0, v_nom_t

    def _solve_exact_p_eq(self, target: float, t_sec: float) -> float:
        fault_active = (self.fault is not None) and (t_sec >= self.t_fault_onset)
        u_req0 = self.kS + self.kV * target
        if fault_active and self.fault.dead_battery:
            a, b, c = 1.35, -10.2, 12.0 * u_req0
            disc = max(0.0, b * b - 4.0 * a * c)
            p_eq = (-b - math.sqrt(disc)) / (2.0 * a)
            return min(1.0, max(0.0, p_eq))
        b0_act, d_f, v_motor = self._exact_fault_params_at(t_sec, 0.7)
        u_req = u_req0 + d_f / max(100.0, b0_act)
        return min(1.0, max(0.0, u_req * NOM_V_NOM / max(7.0, v_motor)))

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        horizon = self.l_plant
        span = 0.0
        used = 0
        for k in range(1, len(self.obs_dt) + 1):
            span += self.obs_dt[-k]
            used = k
            if span >= horizon:
                break
        excess = max(0.0, span - horizon)
        wPred = self.w_true
        t_cur = self.t_now
        d_sub = self.d_ball_sub
        n_sub = len(d_sub) if d_sub is not None else 0

        for k in range(used, 0, -1):
            sdt = max(0.0, self.obs_dt[-k] - excess) if k == used else self.obs_dt[-k]
            if sdt <= 0.0:
                continue
            p_val = self.obs_p[-k]
            n_ms = max(1, int(round(sdt * 1000.0)))
            dt_m = sdt / n_ms
            for _ in range(n_ms):
                b0_act, d_f, v_motor = self._exact_fault_params_at(t_cur, p_val)
                db = float(d_sub[min(n_sub - 1, int(round(t_cur * 1000.0)))]) if n_sub > 0 else 0.0
                if p_val <= 1e-4:
                    dw = -wPred / self.tau_coast - d_f - db
                else:
                    u12 = p_val * v_motor / NOM_V_NOM
                    dw = b0_act * (u12 - (self.kS + self.kV * wPred)) - d_f - db
                wPred = max(0.0, wPred + dw * dt_m)
                t_cur += dt_m

        b0_now, _, _ = self._exact_fault_params_at(self.t_now + horizon, 0.8)
        gain_boost = min(2.0, NOM_B0 / max(1800.0, b0_now))
        ff_exact = self._solve_exact_p_eq(target, self.t_now + horizon)
        err = target - wPred
        out = min(1.0, max(0.0, ff_exact + (self.kP * gain_boost) * err + (self.kQ * gain_boost) * err * abs(err)))

        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        u_eff = out * vComp / NOM_V_NOM
        self._push_hist(u_eff, out, dt)
        self._push_obs(u_eff, out, dt)
        fault_on = (self.fault is not None) and (self.t_now >= self.t_fault_onset)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_ball": 0.0, "p_fault": 1.0 if fault_on else 0.0}


class OnlineBiasGainEstimator:
    """
    Clean Decoupled Equilibrium-Bias + Gain-Slope Estimator:
      1) `u_bias` learns the exact steady-state FF lift (d_true/b0_true or dead-bat sag)
         via accel-gated anti-windup error integration:
           - Above target (err < 0): always trims down -> ZERO overshoot bias (fixes F3!)
           - Below target (err > 0): trims up ONLY when wheel is stalled/slow (a_filt < 180 RPM/s),
             so fault onset converges in <0.45s (fixes F4!) while post-ball recovery ramps
             NEVER wind up u_bias!
      2) `b0_hat` learns effective gain slope a_obs / (u_mid - u_eq0 - u_bias) via 1D RLS
         on clean high-excitation non-ball frames (du > 0.075), including a 1-time replay
         of the fault-onset ramp once u_bias has settled!
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.b0_hat = NOM_B0
        self.P_b0 = 1600.0 ** 2
        self.lam = 0.94
        self.u_bias = 0.0
        self.replayed_ramp = False
        self.settled_frames = 0
        # 45-frame (~1.05s) causal history buffer for 2-frame telescoping & onset ramp replay
        self.raw_buf: List[float] = []
        self.filt_buf: List[float] = []
        self.u_del_buf: List[float] = []
        self.p_del_buf: List[float] = []
        self.dt_buf: List[float] = []
        self.nb_buf: List[bool] = []

    def push_frame(self, rpm_raw: float, rpm_filt: float, u_del: float, p_del: float, dt: float, non_ball: bool):
        self.raw_buf.append(rpm_raw)
        self.filt_buf.append(rpm_filt)
        self.u_del_buf.append(u_del)
        self.p_del_buf.append(p_del)
        self.dt_buf.append(dt)
        self.nb_buf.append(non_ball)
        if len(self.raw_buf) > 45:
            self.raw_buf.pop(0)
            self.filt_buf.pop(0)
            self.u_del_buf.pop(0)
            self.p_del_buf.pop(0)
            self.dt_buf.pop(0)
            self.nb_buf.pop(0)

    def _rls_b0_step(self, idx: int, u_bias_ref: float):
        if idx < 2:
            return
        if not (self.nb_buf[idx] and self.nb_buf[idx - 1] and self.nb_buf[idx - 2]):
            return
        if self.p_del_buf[idx] <= 1e-4 or self.p_del_buf[idx - 1] <= 1e-4:
            return
        dt2 = self.dt_buf[idx] + self.dt_buf[idx - 1]
        if dt2 < 0.025 or dt2 > 0.095:
            return
        w_mid = 0.5 * (self.filt_buf[idx] + self.filt_buf[idx - 2])
        u_mid = 0.5 * (self.u_del_buf[idx] + self.u_del_buf[idx - 1])
        du = u_mid - (NOM_KS + NOM_KV * w_mid + u_bias_ref)
        if du < 0.070:
            return
        a_obs = (self.raw_buf[idx] - self.raw_buf[idx - 2]) / dt2
        if a_obs < 40.0 or a_obs > 2400.0:
            return

        R_meas = (2.0 * (16.0 ** 2)) / (dt2 * dt2) + 180.0 ** 2
        P_pred = self.P_b0 / self.lam
        S = du * du * P_pred + R_meas
        K = (P_pred * du) / S
        err = a_obs - self.b0_hat * du
        self.b0_hat = max(0.45 * NOM_B0, min(1.03 * NOM_B0, self.b0_hat + K * err))
        self.P_b0 = max(140.0 ** 2, min(1800.0 ** 2, (1.0 - K * du) * P_pred))

    def update(
        self,
        pf: float,
        p_ball: float,
        ball_cooldown: float,
        meas_err: float,
        dt: float,
        prior_b0_scale: Optional[float] = None,
    ):
        if pf < 0.15:
            alpha_rel = 1.0 - math.exp(-dt / 0.45)
            self.b0_hat += alpha_rel * (NOM_B0 - self.b0_hat)
            self.u_bias *= math.exp(-dt / 0.45)
            self.P_b0 = 1600.0 ** 2
            self.replayed_ramp = False
            self.settled_frames = 0
            return

        if pf < 0.45 or p_ball >= 0.10 or ball_cooldown > 0.0:
            return

        n = len(self.filt_buf)
        # 2-frame filtered wheel acceleration (checks whether wheel is stalled vs recovering!)
        if n >= 3:
            dt2 = max(0.020, self.dt_buf[-1] + self.dt_buf[-2])
            a_filt = (self.filt_buf[-1] - self.filt_buf[-3]) / dt2
        else:
            a_filt = 0.0

        # 1) Accel-gated equilibrium bias integration:
        #    - Above target: always trim down (prevents overshoot / F3 drift!)
        #    - Below target: trim up ONLY when stalled/crawling (a_filt < 180 RPM/s),
        #      faster when far below target (>20 RPM) so HMM's 380ms detect still settles in <0.3s!
        if meas_err < 0.0:
            e_clamped = max(-80.0, meas_err)
            self.u_bias = max(0.0, self.u_bias + 0.0075 * pf * e_clamped * dt)
        elif a_filt < 180.0:
            e_clamped = min(120.0, meas_err)
            k_up = 0.0115 if meas_err > 20.0 else 0.0065
            self.u_bias = min(0.32, self.u_bias + k_up * pf * e_clamped * dt)

        # 2) Track when u_bias has converged near target -> replay onset recovery ramp once!
        if abs(meas_err) < 24.0 and self.u_bias > 0.025:
            self.settled_frames += 1
        if not self.replayed_ramp and self.settled_frames >= 2 and n >= 8:
            self.replayed_ramp = True
            if prior_b0_scale is not None:
                self.b0_hat = max(0.45 * NOM_B0, min(1.02 * NOM_B0, NOM_B0 * prior_b0_scale))
                self.P_b0 = 900.0 ** 2
            for k in range(2, n):
                self._rls_b0_step(k, self.u_bias)
        elif self.replayed_ramp and n >= 3:
            self._rls_b0_step(n - 1, self.u_bias)
        elif prior_b0_scale is not None:
            # While u_bias is still settling, softly track MMAE's b0 prior if available
            self.b0_hat += (1.0 - math.exp(-dt / 0.25)) * (NOM_B0 * prior_b0_scale - self.b0_hat)


class CtrlAdaptiveFSARecoveryFSA(FSABaseController):
    """
    RecoveryFSA Adaptive Fault Controller (works with HMM_Duration OR MMAE_KalmanBank!):
      - Keeps FULL FSA horizon active (`L_ctrl + tau_f`, NEVER disables FSA!).
      - Uses WriteStamp ball discounting + calm kQ=0.30x (zero overshoot & 7x lower chatter!).
      - Holds confirmed fault belief persistently across 4-ball bursts (real faults don't
        magically heal in 200 ms mid-burst!).
      - Online (u_bias, b0_hat) estimator feeds learned b0_hat & boosted FF directly into
        BOTH FSA prediction AND Quad-PI feedforward!
    """

    def __init__(
        self,
        name: str,
        detector: BaseDecoupledDetector,
        use_det_b0_prior: bool = False,
        alpha_ws: float = 0.65,
        kq_scale: float = 0.30,
    ):
        self.name = name
        self.det = detector
        self.use_det_b0_prior = use_det_b0_prior
        self.alpha_ws = alpha_ws
        self.kq_scale = kq_scale
        self.est_mod = OnlineBiasGainEstimator()
        super().__init__()
        self.kQ = NOM_KQ * kq_scale

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.kQ = NOM_KQ * self.kq_scale
        self.det.reset(init_rpm)
        self.est_mod.reset()
        self.p_fault_smooth = 0.0
        self.ball_cooldown = 0.0
        self.u_ff_extra = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_ball, _, p_fault, est = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt
        )

        if p_ball > 0.25:
            self.ball_cooldown = 0.11
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        meas_err = target - self.rpm_f

        # Asymmetric fault confidence latch: rises fast (~55 ms), decays ONLY during calm
        # steady-state non-ball frames (real mechanical faults don't heal mid-burst!).
        if p_ball < 0.25:
            if p_fault >= self.p_fault_smooth:
                self.p_fault_smooth += (1.0 - math.exp(-dt / 0.055)) * (p_fault - self.p_fault_smooth)
            elif p_fault < 0.20 and self.ball_cooldown <= 0.0 and abs(meas_err) < 25.0:
                self.p_fault_smooth += (1.0 - math.exp(-dt / 2.2)) * (p_fault - self.p_fault_smooth)
        pf = self.p_fault_smooth

        non_ball = (p_ball < 0.10) and (self.ball_cooldown <= 0.0)
        self.est_mod.push_frame(rpm_raw, self.rpm_f, u_del, p_del, dt, non_ball)
        prior_b0 = est.get("b0_scale_hat") if self.use_det_b0_prior else None
        self.est_mod.update(pf, p_ball, self.ball_cooldown, meas_err, dt, prior_b0_scale=prior_b0)

        b0_eff = NOM_B0 * (1.0 - pf) + self.est_mod.b0_hat * pf
        b0_eff = max(0.45 * NOM_B0, min(1.03 * NOM_B0, b0_eff))

        u_target_ff = pf * self.est_mod.u_bias
        self.u_ff_extra += (1.0 - math.exp(-dt / 0.045)) * (u_target_ff - self.u_ff_extra)

        distU_i = (self.kI * self.integ) * vComp / NOM_V_NOM
        distU_total = distU_i + self.u_ff_extra
        u_eq_now = self.kS + self.kV * self.rpm_f + distU_total

        # KEEP FULL FSA HORIZON ACTIVE using learned b0_eff & distU_total!
        orig_b0 = self.b0
        self.b0 = b0_eff
        wPred = self._predict_rpm(self.rpm_f, distU_total, excess_scale=1.0)
        self.b0 = orig_b0

        if self.integ_tgt is None or abs(target - self.integ_tgt) > self.iReset:
            self.integ = 0.0
        self.integ_tgt = target
        iTerm = self.kI * self.integ
        err = target - wPred
        ff = (self.kS + self.kV * target + self.u_ff_extra) * (NOM_V_NOM / vComp)

        # Mild inverse-b0 gain scaling on positive recovery error -> matches Oracle crispness!
        gain_boost = 1.0 + pf * (min(1.65, NOM_B0 / max(2000.0, b0_eff)) - 1.0)
        kP_eff = self.kP * (gain_boost if err > 0.0 else 1.0)
        kQ_eff = self.kQ * (gain_boost if err > 0.0 else 1.0)
        out = min(1.0, max(0.0, ff + kP_eff * err + kQ_eff * err * abs(err) + iTerm))

        if (
            self.kI != 0.0
            and abs(meas_err) < self.iZone
            and not (out >= 1.0 and meas_err > 0.0)
            and not (out <= 0.0 and meas_err < 0.0)
        ):
            self.integ = max(-0.10 / abs(self.kI), min(0.10 / abs(self.kI), self.integ + meas_err * dt))

        u_eff = out * vComp / NOM_V_NOM
        if u_eff > u_eq_now:
            u_hist = u_eq_now + (1.0 - self.alpha_ws * p_ball) * (u_eff - u_eq_now)
        else:
            u_hist = u_eff
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {
            "rpm_f": self.rpm_f,
            "wPred": wPred,
            "p_ball": p_ball,
            "p_fault": pf,
            "b0_hat": b0_eff,
            "u_ff_extra": self.u_ff_extra,
        }


# =============================================================================
# 4. Evaluation Helpers
# =============================================================================
def eval_healthy_controller(ctrl: BaseController, hd: Dict) -> Dict:
    all_rec_true = []
    b4_rec_true = []
    unrec_205 = 0
    tot_interball = 0
    b2_signed = []
    max_ovs = []
    in_win = 0
    tot_shots = 0

    for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in hd["bursts"]:
        ep = run_episode_oracle_aware(ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
        w_sub = ep["w_true_sub"]

        _, rt, _, b4t, unrec, n_ib = compute_ball_recovery_times(
            ts_l, ep["rpm_filt_loop"], w_sub, pulses, last_ball_window_s=0.900
        )
        all_rec_true.extend(rt)
        b4_rec_true.append(b4t)
        unrec_205 += unrec
        tot_interball += n_ib

        for k_b, p in enumerate(pulses):
            idx_c = min(len(w_sub) - 1, int(round(p[0] * 1000.0)))
            err_c = float(w_sub[idx_c] - TARGET_RPM)
            tot_shots += 1
            if abs(err_c) <= SAFE_WINDOW_RPM:
                in_win += 1
            if k_b == 1:
                b2_signed.append(err_c)

        i0 = int(round(pulses[0][0] * 1000.0))
        i1 = min(len(w_sub), int(round((pulses[-1][0] + 0.45) * 1000.0)))
        max_ovs.append(max(0.0, float(np.max(w_sub[i0:i1]) - TARGET_RPM)))

    ts_c, n_c, vt_c, vm_c, db_c, fd_c = hd["calm"]
    calm_ep = run_episode_oracle_aware(ctrl, ts_c, n_c, vt_c, vm_c, db_c, fd_c)
    cm = ts_c >= 2.0
    calm_pow_std = float(np.std(calm_ep["pow_loop"][cm]))

    return {
        "rec_time_true_med_ms": round(float(np.median(all_rec_true)), 1),
        "rec_time_full_true_ms": round(float(np.median(b4_rec_true)), 1),
        "unrec_at_205ms_pct": round(100.0 * unrec_205 / max(1, tot_interball), 1),
        "overshoot_mean_rpm": round(float(np.mean(max_ovs)), 1),
        "overshoot_p90_rpm": round(float(np.percentile(max_ovs, 90)), 1),
        "ball2_err_signed_rpm": round(float(np.mean(b2_signed)), 1),
        "pct_in_safe_window": round(100.0 * in_win / max(1, tot_shots), 1),
        "calm_pow_std": round(calm_pow_std, 4),
    }


def eval_fault_controller(
    ctrl: BaseController,
    fcfg: FaultConfig,
    burst_trials: List,
    single_trials: List,
) -> Dict:
    det_times_ms = []
    ss_errs = []
    pow_p2ps = []
    burst_b4_true = []
    burst_in_win = 0
    burst_tot_shots = 0
    b0_hats_end = []
    u_biases_end = []
    single_rec_true = []
    single_ovs = []

    for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses, t_fault, v_n_l) in burst_trials:
        ep = run_episode_oracle_aware(
            ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l,
            fault=fcfg, t_fault_onset=t_fault, v_noise_loop=v_n_l,
        )
        w_sub = ep["w_true_sub"]
        t_b0 = pulses[0][0]

        pf_arr = ep["p_fault_loop"]
        idx_after = np.where((ts_l >= t_fault) & (ts_l < t_b0 - 0.05) & (pf_arr > 0.85))[0]
        if len(idx_after) > 0:
            det_times_ms.append((float(ts_l[idx_after[0]]) - t_fault) * 1000.0)

        i_ss0 = min(len(w_sub) - 1, int(round((t_fault + 0.80) * 1000.0)))
        i_ss1 = min(len(w_sub), int(round((t_fault + 1.45) * 1000.0)))
        ss_errs.append(float(np.mean(w_sub[i_ss0:i_ss1] - TARGET_RPM)))

        m_lc = (ts_l >= t_fault + 0.60) & (ts_l <= t_fault + 1.45)
        if np.any(m_lc):
            p_seg = ep["pow_loop"][m_lc]
            pow_p2ps.append(float(np.max(p_seg) - np.min(p_seg)))

        _, _, _, b4t, _, _ = compute_ball_recovery_times(
            ts_l, ep["rpm_filt_loop"], w_sub, pulses, last_ball_window_s=1.500
        )
        burst_b4_true.append(b4t)

        for p in pulses:
            idx_c = min(len(w_sub) - 1, int(round(p[0] * 1000.0)))
            err_c = float(w_sub[idx_c] - TARGET_RPM)
            burst_tot_shots += 1
            if abs(err_c) <= SAFE_WINDOW_RPM:
                burst_in_win += 1

        if hasattr(ctrl, "est_mod"):
            b0_hats_end.append(ctrl.est_mod.b0_hat / NOM_B0)
            u_biases_end.append(ctrl.est_mod.u_bias)

    for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses, t_fault, v_n_l) in single_trials:
        ep = run_episode_oracle_aware(
            ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l,
            fault=fcfg, t_fault_onset=t_fault, v_noise_loop=v_n_l,
        )
        w_sub = ep["w_true_sub"]
        _, _, _, b1t, _, _ = compute_ball_recovery_times(
            ts_l, ep["rpm_filt_loop"], w_sub, pulses, last_ball_window_s=1.500
        )
        single_rec_true.append(b1t)
        i0 = int(round(pulses[0][0] * 1000.0))
        i1 = min(len(w_sub), int(round((pulses[0][0] + 1.2) * 1000.0)))
        single_ovs.append(max(0.0, float(np.max(w_sub[i0:i1]) - TARGET_RPM)))

    mean_p2p = float(np.mean(pow_p2ps)) if pow_p2ps else 0.0
    return {
        "fault_detect_med_ms": round(float(np.median(det_times_ms)), 1) if det_times_ms else None,
        "ss_rpm_err": round(float(np.mean(ss_errs)), 1),
        "pow_p2p": round(mean_p2p, 3),
        "limit_cycle": bool(mean_p2p > 0.35),
        "single_ball_rec_true_ms": round(float(np.median(single_rec_true)), 1),
        "single_ball_ov_rpm": round(float(np.mean(single_ovs)), 1),
        "burst4_rec_true_ms": round(float(np.median(burst_b4_true)), 1),
        "burst4_pct_safe": round(100.0 * burst_in_win / max(1, burst_tot_shots), 1),
        "learned_b0_scale_med": round(float(np.median(b0_hats_end)), 2) if b0_hats_end else None,
        "learned_u_bias_med": round(float(np.median(u_biases_end)), 3) if u_biases_end else None,
    }


# =============================================================================
# 5. Main Driver
# =============================================================================
def main():
    t0 = time.time()
    empirical_pulses = load_empirical_pulses()
    n_bursts = 40
    calm_sec = 120.0
    n_fault_trials = 25

    dt_sub = 0.001
    burst_dur = 2.4
    ts_sub_burst = np.arange(int(round(burst_dur / dt_sub)) + 1) * dt_sub
    ts_sub_calm = np.arange(int(round(calm_sec / dt_sub)) + 1) * dt_sub
    fault_dur = 4.6
    ts_sub_fault = np.arange(int(round(fault_dur / dt_sub)) + 1) * dt_sub

    # Exact same paired Healthy datasets (S0_Nominal & S2_Noise3x) as decoupled_benchmark.py!
    healthy_data: Dict[str, Dict] = {}
    for s_idx, cfg in enumerate(HEALTHY_SCENARIOS[:2]):
        rng = np.random.default_rng(20261221 + s_idx * 1000)
        burst_seeds = []
        for _ in range(n_bursts):
            ts_l = sample_loop_schedule(rng, burst_dur, cfg)
            n_l = generate_encoder_noise(rng, ts_l, cfg.noise_mult)
            t_first = 0.55 + float(rng.uniform(-0.03, 0.03))
            pulses = sample_ball_pulses(rng, empirical_pulses, t_first, cfg.burst_spacing, n_balls=4)
            ball_times = [p[0] for p in pulses]
            vt_s, vm_l = generate_battery_profile(rng, ts_sub_burst, ts_l, cfg, is_burst=True, ball_times=ball_times)
            db_s = build_disturbance_array(ts_sub_burst, pulses)
            fd_l = (ts_l >= t_first - 0.15) & (ts_l <= ball_times[-1] + 0.30)
            burst_seeds.append((ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses))

        ts_calm = sample_loop_schedule(rng, calm_sec, cfg)
        n_calm = generate_encoder_noise(rng, ts_calm, cfg.noise_mult)
        vt_calm, vm_calm = generate_battery_profile(rng, ts_sub_calm, ts_calm, cfg, is_burst=False)
        db_calm = np.zeros(len(ts_sub_calm), dtype=np.float64)
        fd_calm = np.ones(len(ts_calm), dtype=bool)
        healthy_data[cfg.name] = {
            "cfg": cfg,
            "bursts": burst_seeds,
            "calm": (ts_calm, n_calm, vt_calm, vm_calm, db_calm, fd_calm),
        }

    # Exact same paired Fault datasets (4-ball burst + paired 1-ball single-shot under fault!)
    fault_burst_data: Dict[str, List] = {}
    fault_single_data: Dict[str, List] = {}
    nom_cfg = HEALTHY_SCENARIOS[0]
    for f_idx, fcfg in enumerate(FAULTS):
        rng = np.random.default_rng(20269000 + f_idx * 500)
        b_trials = []
        s_trials = []
        for _ in range(n_fault_trials):
            ts_l = sample_loop_schedule(rng, fault_dur, nom_cfg)
            n_l = generate_encoder_noise(rng, ts_l, 1.0)
            v_n_l = rng.normal(0.0, 0.06, size=len(ts_l))
            t_fault = 0.70 + float(rng.uniform(-0.04, 0.04))
            t_first_ball = 2.30 + float(rng.uniform(-0.03, 0.03))
            pulses4 = sample_ball_pulses(rng, empirical_pulses, t_first_ball, BURST_SPACING_S, n_balls=4)
            ball_times4 = [p[0] for p in pulses4]
            f_sc = ScenarioConfig(name=fcfg.name, v_start=fcfg.v_start, v_end=fcfg.v_end, v_noise_std=0.06)
            vt_s, vm_l = generate_battery_profile(rng, ts_sub_fault, ts_l, f_sc, is_burst=True, ball_times=ball_times4)
            db_s4 = build_disturbance_array(ts_sub_fault, pulses4)
            fd_l4 = (ts_l >= t_first_ball - 0.15) & (ts_l <= ball_times4[-1] + 0.30)
            b_trials.append((ts_l, n_l, vt_s, vm_l, db_s4, fd_l4, pulses4, t_fault, v_n_l))

            pulses1 = [pulses4[0]]
            db_s1 = build_disturbance_array(ts_sub_fault, pulses1)
            fd_l1 = (ts_l >= t_first_ball - 0.15) & (ts_l <= pulses1[0][0] + 0.30)
            s_trials.append((ts_l, n_l, vt_s, vm_l, db_s1, fd_l1, pulses1, t_fault, v_n_l))

        fault_burst_data[fcfg.name] = b_trials
        fault_single_data[fcfg.name] = s_trials

    # =========================================================================
    # PART A: Healthy Ball-Shot Comparison Table (S0_Nominal & S2_Noise3x)
    # =========================================================================
    print("=" * 104)
    print("TABLE A: HEALTHY BALL-SHOT RECOVERY (S0_Nominal & S2_Noise3x — Old SoftFSA vs WriteStamp vs Oracle)")
    print("=" * 104)
    table_a = {}
    for s_name in ("S0_Nominal", "S2_Noise3x"):
        hd = healthy_data[s_name]
        table_a[s_name] = {}
        ctrls_a = [
            FSABaseController(),
            CtrlSoftFSADriven("IMM3_SoftFSA (old)", DecIMM3Bayes()),
            CtrlSoftFSADriven("HMM_SoftFSA (old)", DecHMMDuration()),
            CtrlWriteStampFSA("HMM_WriteStamp (nom kQ)", DecHMMDuration(), alpha=0.50, kq_scale=1.00),
            CtrlWriteStampFSA("IMM3_WriteStamp (nom kQ)", DecIMM3Bayes(), alpha=0.50, kq_scale=1.00),
            CtrlWriteStampFSA("HMM_WriteStamp (kQ*0.30)", DecHMMDuration(), alpha=0.65, kq_scale=0.30),
            CtrlWriteStampFSA("IMM3_WriteStamp (kQ*0.30)", DecIMM3Bayes(), alpha=0.65, kq_scale=0.30),
            CtrlOracleBallKnow("Oracle_BallKnow (nom kQ)", kq_scale=1.00),
            CtrlOracleBallKnow("Oracle_BallKnow (kQ*0.30)", kq_scale=0.30),
        ]
        print(f"\n--- {s_name} ---")
        print(
            f"{'Controller':<26} | {'Rec(full)':>9} | {'Unrec@205':>9} | "
            f"{'Overshoot':>9} | {'Ov p90':>7} | {'B2 Err':>8} | {'%±64.3':>7} | {'Chatter':>8}"
        )
        print("-" * 100)
        for c in ctrls_a:
            m = eval_healthy_controller(c, hd)
            table_a[s_name][c.name] = m
            print(
                f"{c.name:<26} | {m['rec_time_full_true_ms']:7.1f}ms | {m['unrec_at_205ms_pct']:8.1f}% | "
                f"{m['overshoot_mean_rpm']:+8.1f} | {m['overshoot_p90_rpm']:+6.1f} | {m['ball2_err_signed_rpm']:+8.1f} | "
                f"{m['pct_in_safe_window']:6.1f}% | {m['calm_pow_std']:8.4f}"
            )

    # =========================================================================
    # PART B: Mechanism Fault Recovery Table (F1..F4) — 1-Ball & 4-Ball Burst vs Oracle!
    # =========================================================================
    print("\n" + "=" * 116)
    print("TABLE B: MECHANISM FAULT RECOVERY (1-Ball vs 4-Ball Burst — RecoveryFSA Online Estimator vs Oracle_PhysicalLimit)")
    print("=" * 116)
    table_b = {}
    for fcfg in FAULTS:
        table_b[fcfg.name] = {}
        ctrls_b = [
            FSABaseController(),
            CtrlFaultAdaptFFBoostDeRate(),
            CtrlMMAEAdaptiveFSA(),
            CtrlAdaptiveFSARecoveryFSA(
                "HMM_AdaptiveFSA_RecoveryFSA", DecHMMDuration(), use_det_b0_prior=False,
                alpha_ws=0.65, kq_scale=0.30,
            ),
            CtrlAdaptiveFSARecoveryFSA(
                "MMAE_AdaptiveFSA_RecoveryFSA", DecMMAEKalmanBank(), use_det_b0_prior=True,
                alpha_ws=0.65, kq_scale=0.30,
            ),
            CtrlOraclePhysicalLimit(),
        ]
        print(f"\n--- {fcfg.name} ({fcfg.desc}) ---")
        print(
            f"{'Controller':<26} | {'SS Err':>7} | {'LimCyc(p2p)':>12} | "
            f"{'1-Ball Rec':>10} | {'1B Ov':>6} | {'4-Ball Rec':>10} | {'%±64.3':>7} | {'b0_hat':>6} | {'u_bias':>6}"
        )
        print("-" * 114)
        for c in ctrls_b:
            m = eval_fault_controller(c, fcfg, fault_burst_data[fcfg.name], fault_single_data[fcfg.name])
            table_b[fcfg.name][c.name] = m
            lc_s = f"{'YES' if m['limit_cycle'] else 'NO':<3} ({m['pow_p2p']:.2f})"
            r1 = ">1500ms" if m["single_ball_rec_true_ms"] >= 1480 else f"{m['single_ball_rec_true_ms']:.0f}ms"
            r4 = ">1500ms" if m["burst4_rec_true_ms"] >= 1480 else f"{m['burst4_rec_true_ms']:.0f}ms"
            b0s = f"{m['learned_b0_scale_med']:.2f}x" if m["learned_b0_scale_med"] is not None else "—"
            ubs = f"+{m['learned_u_bias_med']:.3f}" if m["learned_u_bias_med"] is not None else "—"
            print(
                f"{c.name:<26} | {m['ss_rpm_err']:+6.1f} | {lc_s:>12} | "
                f"{r1:>10} | {m['single_ball_ov_rpm']:+5.1f} | {r4:>10} | {m['burst4_pct_safe']:6.1f}% | {b0s:>6} | {ubs:>6}"
            )

    out_path = os.path.join(SCRIPT_DIR, "exp2_results.json")
    payload = {
        "meta": {
            "runtime_sec": round(time.time() - t0, 1),
            "fault_defs": {f.name: f.desc for f in FAULTS},
            "playoff_real_belt_slip_ref": {
                "diag_1703_080557": {
                    "ss_err_med_rpm": -62.0,
                    "extra_u_med": 0.211,
                    "extra_u_p10_p90": [0.096, 0.470],
                    "spinup_b0_eff_med": 1597,
                    "spinup_b0_scale_med": 0.36,
                    "spinup_b0_p10_p90": [65, 2761],
                },
                "diag_1715_081240": {
                    "ss_err_med_rpm": -62.0,
                    "pow_med": 0.957,
                    "extra_u_med": 0.351,
                    "extra_u_p10_p90": [0.214, 0.487],
                    "spinup_b0_eff_med": 1439,
                    "spinup_b0_scale_med": 0.32,
                    "spinup_b0_p10_p90": [-56, 2558],
                },
            },
        },
        "table_a_healthy": table_a,
        "table_b_faults": table_b,
    }
    with open(out_path, "w") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved results to {out_path} in {payload['meta']['runtime_sec']}s")


if __name__ == "__main__":
    main()
