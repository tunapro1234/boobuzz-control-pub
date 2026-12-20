#!/usr/bin/env python3
"""
Decoupled Ball-Impact vs Mechanism-Fault Detection & Recovery Benchmark
(FTC 25577 Zaganos — Shooter Control Research Suite)

Reuses the empirically calibrated 1 ms flywheel plant from sim_benchmark.py:
- Strictly decouples P_ball (short 70-100 ms ball impulse) from P_fault
  (persistent mechanism mismatch: belt slip, extra friction, dead high-R battery, 1-motor loss).
- Part 1: Benchmarks 7 progressive-certainty decoupled detection algorithms
  (IMM3_Bayes, GLRT_WillskyJones, HMM_Duration, MatchedFilter_Bayes,
   MMAE_KalmanBank, BOCPD, ParticleFilter_SMC).
- Part 2: Strictly separated intuitive controller benchmarks:
  - Table A: Healthy Mechanism Ball-Shot Recovery (Recovery Time ms, Overshoot, B2 Err, %±64.3, Chatter)
  - Table B: Mechanism Fault Recovery across F1..F4 (Fault Detect ms, SS Err, Limit Cycle, Post-Fault Recovery ms, %±64.3)

"""

import json
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

# Import calibrated plant & utilities from sim_benchmark.py in same directory
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from sim_benchmark import (
    BURST_SPACING_S,
    NOM_B0,
    NOM_IRESET,
    NOM_IZONE,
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
    CtrlClassicalSIMCPI,
    CtrlDelayedESOFSA,
    CtrlEventFSA,
    DetShotDetector,
    FSABaseController,
    ScenarioConfig,
    build_disturbance_array,
    generate_battery_profile,
    generate_encoder_noise,
    sample_ball_pulses,
    sample_loop_schedule,
)


# =============================================================================
# 1. Extended Plant & Fault Configurations
# =============================================================================
@dataclass
class FaultConfig:
    name: str
    desc: str
    b0_scale: float = 1.0
    d_persist_u: float = 0.0          # extra persistent drag in nominal 12V-u units (d_rpm_s = d_persist_u * NOM_B0)
    dead_battery: bool = False        # F3_DeadBatHighR: V_oc=10.2V + high-R bus/motor sag
    v_start: float = 11.4
    v_end: float = 11.0


FAULTS: List[FaultConfig] = [
    FaultConfig(
        name="F1_BeltSlip40",
        desc="40% belt slip (0.60x b0 + 0.085u slip loss)",
        b0_scale=0.60,
        d_persist_u=0.085,
        v_start=11.4,
        v_end=11.0,
    ),
    FaultConfig(
        name="F2_ExtraFriction",
        desc="+0.15u bearing/friction drag",
        b0_scale=1.00,
        d_persist_u=0.150,
        v_start=11.4,
        v_end=11.0,
    ),
    FaultConfig(
        name="F3_DeadBatHighR",
        desc="Dead 10.2V battery + high internal R sag",
        b0_scale=1.00,
        d_persist_u=0.0,
        dead_battery=True,
        v_start=11.4,
        v_end=11.2,
    ),
    FaultConfig(
        name="F4_OneMotor50",
        desc="1-motor loss (0.50x b0 + 0.095u dead-motor drag)",
        b0_scale=0.50,
        d_persist_u=0.095,
        v_start=11.5,
        v_end=11.2,
    ),
]

HEALTHY_SCENARIOS: List[ScenarioConfig] = [
    ScenarioConfig(
        name="S0_Nominal",
        noise_mult=1.0,
        v_start=11.5,
        v_end=10.5,
        heavy_sag=False,
        v_noise_std=0.06,
        l_plant=NOM_L_PLANT,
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
        l_plant=NOM_L_PLANT,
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
        l_plant=NOM_L_PLANT,
        dt_mean=0.024,
        dt_std=0.003,
        dt_min=0.016,
        dt_max=0.036,
        b0_scale=1.0,
    ),
]


def load_empirical_pulses() -> List[Tuple[float, float]]:
    """Load empirically fitted Q14/Q25 ball pulses from sim_results.json (fast, exact)."""
    sim_json = os.path.join(SCRIPT_DIR, "sim_results.json")
    pulses: List[Tuple[float, float]] = []
    if os.path.exists(sim_json):
        with open(sim_json, "r") as f:
            data = json.load(f)
        for v in data.get("step1_validation", {}).values():
            for p in v.get("fitted_pulses", []):
                pulses.append((float(p["dur_ms"]) / 1000.0, float(p["area_rpm"])))
    if not pulses:
        pulses = [(0.082, 148.0), (0.073, 146.0), (0.085, 152.0), (0.084, 146.0)]
    return pulses


def nominal_accel(w: float, u_del: float, p_del: float) -> float:
    if p_del <= 1e-4:
        return -w / NOM_TAU_COAST
    return NOM_B0 * (u_del - (NOM_KS + NOM_KV * w))


# =============================================================================
# 2. Closed-Loop 1 ms Plant Runner Supporting Dynamic Fault Injection
# =============================================================================
def run_episode_ext(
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
    1 ms continuous-time flywheel plant with optional mid-episode mechanism fault injection
    (belt slip, extra friction, dead high-R battery with load-dependent sag, 1-motor loss).
    """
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
    u_del_loop = np.zeros(m_loops, dtype=np.float64)
    p_del_loop = np.zeros(m_loops, dtype=np.float64)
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
                # Dead 10.2V battery with high internal R:
                # Hub sees slowly-sampled bus sag (10.2 - 0.30*p); motor terminals suffer
                # additional high-R / PWM peak / connector drop (-1.05*p)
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

        # 50 ms REV Hub voltage cache when dynamic dead_battery is active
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
        out, info = ctrl.step(raw, v_now, target, bool(feeding_loop[i]), dt)
        p_cmd = out

        w_true_loop[i] = w
        rpm_raw_loop[i] = raw
        rpm_filt_loop[i] = info["rpm_f"]
        pow_loop[i] = out
        v_meas_used[i] = v_now
        p_ball_loop[i] = info.get("p_ball", info.get("p_k", 0.0))
        p_fault_loop[i] = info.get("p_fault", 0.0)
        u_d, p_d = ctrl._get_delayed_cmd(NOM_L_PLANT)
        u_del_loop[i] = u_d
        p_del_loop[i] = p_d

    return {
        "w_true_sub": w_at_sub,
        "w_true_loop": w_true_loop,
        "rpm_raw_loop": rpm_raw_loop,
        "rpm_filt_loop": rpm_filt_loop,
        "pow_loop": pow_loop,
        "v_meas_loop": v_meas_used,
        "u_del_loop": u_del_loop,
        "p_del_loop": p_del_loop,
        "p_ball_loop": p_ball_loop,
        "p_fault_loop": p_fault_loop,
    }


# =============================================================================
# 3. Part 1: 7 Progressive-Certainty Decoupled Detectors (P_ball vs P_fault)
# =============================================================================
class BaseDecoupledDetector:
    name: str = "Base"
    est_java_loc: int = 50
    est_ops_per_loop: int = 50
    ftc_feasibility: str = "Easy"

    def reset(self, init_rpm: float = TARGET_RPM):
        raise NotImplementedError

    def update(
        self,
        rpm_raw: float,
        rpm_filt: float,
        u_del: float,
        p_del: float,
        target: float,
        feeding: bool,
        dt: float,
    ) -> Tuple[bool, float, bool, float, Dict[str, float]]:
        """
        Returns:
            (ball_trig, p_ball, fault_trig, p_fault, extra_dict)
            extra_dict contains causal estimates: 'd_hat' [RPM/s], 'b0_scale_hat'
        """
        raise NotImplementedError


def _sigmoid(x: float) -> float:
    x = max(-18.0, min(18.0, x))
    return 1.0 / (1.0 + math.exp(-x))


class _NonBallResidualTracker:
    """
    Lightweight causal tracker of persistent non-ball acceleration deficit d_hat [RPM/s]
    and calm measurement noise variance R_est.
    Critically: gates out active ball pulses + short 90ms post-ball tail so a healthy
    4-ball burst NEVER leaks into persistent fault estimation!
    """

    def __init__(self, r_nom_std: float = 15.0):
        self.r_nom_std = r_nom_std
        self.reset(TARGET_RPM)

    def reset(self, init_rpm: float = TARGET_RPM):
        self.prev_raw = init_rpm
        self.prev_filt = init_rpm
        self.r_est_var = self.r_nom_std ** 2
        self.d_hat = 0.0
        self.initialized = False
        self.ball_cooldown = 0.0

    def update_noise_and_bias(
        self,
        rpm_raw: float,
        rpm_filt: float,
        u_del: float,
        p_del: float,
        dt: float,
        p_ball: float,
        innov0: float,
        S0: float,
        R_use: float,
    ) -> float:
        """Returns instantaneous 1-step acceleration residual r_k = a_nom - a_obs [RPM/s]."""
        if not self.initialized or dt <= 1e-4:
            self.prev_raw = rpm_raw
            self.prev_filt = rpm_filt
            self.initialized = True
            return 0.0

        a_nom = nominal_accel(self.prev_filt, u_del, p_del)
        a_obs = (rpm_raw - self.prev_raw) / dt
        r_inst = a_nom - a_obs

        # Update calm measurement noise floor when clearly not in a ball drop
        if p_ball < 0.25 and abs(rpm_filt - self.prev_filt) < 18.0:
            est_r = max(self.r_nom_std ** 2, min(55.0 ** 2, innov0 * innov0 - max(0.0, S0 - R_use)))
            alpha_r = 1.0 - math.exp(-dt / 1.2)
            self.r_est_var += alpha_r * (est_r - self.r_est_var)

        if p_ball > 0.35:
            self.ball_cooldown = 0.085
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        # Update persistent non-ball deficit estimate (slow EWMA, gated out during balls)
        if self.ball_cooldown <= 0.0 and p_ball < 0.20:
            r_clip = max(-400.0, min(1400.0, r_inst))
            alpha_d = 1.0 - math.exp(-dt / 0.26)
            self.d_hat = max(0.0, self.d_hat + alpha_d * (r_clip - self.d_hat))

        self.prev_raw = rpm_raw
        self.prev_filt = rpm_filt
        return r_inst


# -----------------------------------------------------------------------------
# Algorithm 1: IMM3_Bayes (3-Mode Interacting Multiple Model: Nominal / Ball / Fault)
# -----------------------------------------------------------------------------
class DecIMM3Bayes(BaseDecoupledDetector):
    name = "IMM3_Bayes"
    est_java_loc = 115
    est_ops_per_loop = 140
    ftc_feasibility = "Very Easy (<0.05 ms)"

    def __init__(self):
        self.d_ball_nom = 1950.0
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        # 3 Modes: M0=Nominal, M1=Ball, M2=Mechanism Fault
        self.mu = [0.985, 0.010, 0.005]
        self.x = [init_rpm, init_rpm, init_rpm]
        self.P = [225.0, 225.0, 225.0]
        # Online persistent deficit state inside M2
        self.d_m2 = 380.0
        # Separate slow fault-regime latch so brief 80ms ball pulses under fault don't erase fault belief
        self.p_fault_regime = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.r_est_var = 15.0 ** 2
        self.ball_age = 0.0
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.x = [rpm_raw, rpm_raw, rpm_raw]
            self.P = [225.0, 225.0, 225.0]
            self.mu = [0.985, 0.010, 0.005]
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Continuous-time 3x3 Markov transition matrix Pi(dt)
        # Key physics: M1 (Ball) has fast exit (~90 ms) and does NOT transition directly into M2 (Fault).
        # M2 (Fault) has rare entry from M0 and high persistence once entered.
        lam01 = 1.8 if active_feed else 0.15
        lam02 = 0.025
        # Ball duration fatigue: if M1 stays active > 110ms, push exit faster
        lam10 = 11.5 if self.ball_age < 0.11 else 25.0
        lam12 = 0.005
        lam20 = 0.35
        lam21 = 1.6 if active_feed else 0.05

        p01 = 1.0 - math.exp(-lam01 * dt)
        p02 = 1.0 - math.exp(-lam02 * dt)
        p00 = max(1e-4, 1.0 - p01 - p02)

        p10 = 1.0 - math.exp(-lam10 * dt)
        p12 = 1.0 - math.exp(-lam12 * dt)
        p11 = max(1e-4, 1.0 - p10 - p12)

        p20 = 1.0 - math.exp(-lam20 * dt)
        p21 = 1.0 - math.exp(-lam21 * dt)
        p22 = max(1e-4, 1.0 - p20 - p21)

        Pi = (
            (p00, p01, p02),
            (p10, p11, p12),
            (p20, p21, p22),
        )

        # 1. IMM Mixing
        c = [0.0, 0.0, 0.0]
        for j in range(3):
            c[j] = max(1e-12, Pi[0][j] * self.mu[0] + Pi[1][j] * self.mu[1] + Pi[2][j] * self.mu[2])

        x_mix = [0.0, 0.0, 0.0]
        P_mix = [0.0, 0.0, 0.0]
        for j in range(3):
            xm = 0.0
            for i in range(3):
                xm += (Pi[i][j] * self.mu[i] / c[j]) * self.x[i]
            pm = 0.0
            for i in range(3):
                wij = Pi[i][j] * self.mu[i] / c[j]
                dx = self.x[i] - xm
                pm += wij * (self.P[i] + dx * dx)
            x_mix[j] = xm
            P_mix[j] = pm

        # 2. Mode-matched KF prediction & likelihood
        R_use = max(15.0 ** 2, 1.18 * self.r_est_var)
        # If fault regime is already established, ball mode expects ball ON TOP OF fault deficit!
        d_base_for_ball = self.d_m2 * self.p_fault_regime
        log_lik = [0.0, 0.0, 0.0]
        x_upd = [0.0, 0.0, 0.0]
        P_upd = [0.0, 0.0, 0.0]
        innov0 = 0.0
        S0 = R_use
        innov2 = 0.0
        S2 = R_use

        for j in range(3):
            xm = x_mix[j]
            if p_del <= 1e-4:
                a_mot = -xm / NOM_TAU_COAST
                F = max(0.5, 1.0 - dt / NOM_TAU_COAST)
            else:
                a_mot = NOM_B0 * (u_del - (NOM_KS + NOM_KV * xm))
                F = max(0.5, 1.0 - NOM_B0 * NOM_KV * dt)

            if j == 0:
                d_load = 0.0
                q_std = 160.0
            elif j == 1:
                d_load = self.d_ball_nom + d_base_for_ball
                q_std = 640.0
            else:
                d_load = self.d_m2
                q_std = 215.0

            xp = max(0.0, xm + (a_mot - d_load) * dt)
            Q = (q_std * dt) ** 2 + 16.0
            Pp = F * F * P_mix[j] + Q
            innov = rpm_raw - xp
            S = Pp + R_use
            if j == 0:
                innov0, S0 = innov, S
            elif j == 2:
                innov2, S2 = innov, S

            z2 = min(20.0, (innov * innov) / S)
            log_lik[j] = -0.5 * math.log(S) - 0.5 * z2
            K = Pp / S
            x_upd[j] = max(0.0, xp + K * innov)
            P_upd[j] = max(1.0, (1.0 - K) * Pp)

        # 3. Mode posterior update
        scores = [log_lik[j] + math.log(c[j]) for j in range(3)]
        m_max = max(scores)
        exps = [math.exp(s - m_max) for s in scores]
        tot = sum(exps)
        self.mu = [e / tot for e in exps]
        self.x = x_upd
        self.P = P_upd

        p_ball = self.mu[1]
        if p_ball > 0.40:
            self.ball_age += dt
        else:
            self.ball_age = max(0.0, self.ball_age - 2.0 * dt)

        # Update M2's persistent deficit d_m2 ONLY on non-ball frames (keeps healthy balls out of M2!)
        if p_ball < 0.25:
            # Measurement of d_m2 from innov2: innov2 = rpm_raw - (xp_nom - d_m2*dt) -> d_obs = d_m2 - innov2/dt
            d_obs = max(210.0, min(1450.0, self.d_m2 - innov2 / max(dt, 0.012)))
            if self.mu[2] > 0.15:
                alpha_d2 = 1.0 - math.exp(-dt / 0.22)
                self.d_m2 += alpha_d2 * (d_obs - self.d_m2)
            else:
                self.d_m2 += (1.0 - math.exp(-dt / 0.5)) * (380.0 - self.d_m2)

        # Smooth fault regime tracker: advances only on non-ball frames, holds during 80ms ball pulses
        if p_ball < 0.30:
            alpha_fr = 1.0 - math.exp(-dt / 0.08)
            self.p_fault_regime += alpha_fr * (self.mu[2] - self.p_fault_regime)
        p_fault = max(self.mu[2], self.p_fault_regime)

        # Online calm noise variance tracker (adapts quickly on 3x noise while ignoring large drops)
        if p_ball < 0.30 and p_fault < 0.25 and (innov0 > -95.0 or self.mu[0] > 0.65):
            est_r = max(15.0 ** 2, min(60.0 ** 2, innov0 * innov0 - max(0.0, S0 - R_use)))
            alpha_r = 1.0 - math.exp(-dt / 0.45)
            self.r_est_var += alpha_r * (est_r - self.r_est_var)

        # Discrete triggers with hysteresis
        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.90:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        d_hat = self.d_m2 * p_fault
        return ball_trig, p_ball, fault_trig, p_fault, {"d_hat": d_hat, "b0_scale_hat": 1.0 - 0.35 * p_fault}


# -----------------------------------------------------------------------------
# Algorithm 2: GLRT_WillskyJones (Multi-Hypothesis Impulse vs Persistent Step GLRT)
# -----------------------------------------------------------------------------
class DecGLRTWillskyJones(BaseDecoupledDetector):
    name = "GLRT_WillskyJones"
    est_java_loc = 125
    est_ops_per_loop = 220
    ftc_feasibility = "Easy (<0.08 ms)"

    def __init__(self):
        self.win_len = 20  # ~480 ms buffer
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        self.w_kf = init_rpm
        self.P_kf = 225.0
        self.r_est_var = 15.0 ** 2
        self.innov_buf: List[float] = []
        self.S_buf: List[float] = []
        self.dt_buf: List[float] = []
        self.ball_mask_buf: List[float] = []  # 1.0 if frame explained by transient ball impulse
        self.d_hat = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.p_fault_s = 0.0
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.w_kf = rpm_raw
            self.P_kf = 225.0
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Nominal KF prediction (pure physical nominal model -> exposes both balls and faults!)
        a_mot = nominal_accel(self.w_kf, u_del, p_del)
        F = max(0.5, 1.0 - (dt / NOM_TAU_COAST if p_del <= 1e-4 else NOM_B0 * NOM_KV * dt))
        wp = max(0.0, self.w_kf + a_mot * dt)
        Q = (165.0 * dt) ** 2 + 16.0
        Pp = F * F * self.P_kf + Q
        R_use = max(15.0 ** 2, 1.15 * self.r_est_var)
        innov = rpm_raw - wp
        S = Pp + R_use
        K = Pp / S
        # Track state cleanly (will apply ball-exit state reset below if ball impulse detected)
        w_kf_next = max(0.0, wp + K * innov)
        self.P_kf = max(1.0, (1.0 - K) * Pp)

        self.innov_buf.append(innov)
        self.S_buf.append(S)
        self.dt_buf.append(dt)
        self.ball_mask_buf.append(0.0)
        if len(self.innov_buf) > self.win_len:
            self.innov_buf.pop(0)
            self.S_buf.pop(0)
            self.dt_buf.pop(0)
            self.ball_mask_buf.pop(0)

        n = len(self.innov_buf)

        # --- Hypothesis 1: Ball Impulse GLRT (70-85 ms raised-cosine template ending near now) ---
        d_base = min(650.0, self.d_hat * self.p_fault_s)
        best_glr_ball = 0.0
        cur_nu_adj = -(self.innov_buf[-1] + d_base * self.dt_buf[-1] * 0.50)
        if active_feed and cur_nu_adj > 10.0:
            tpl_shapes = (
                (1.0,),
                (0.65, 1.0),
                (0.55, 1.0, 0.80),
                (0.45, 0.95, 1.0, 0.55),
            )
            for L in range(1, min(5, n + 1)):
                tpl = tpl_shapes[L - 1]
                num = 0.0
                den = 0.0
                for j in range(L):
                    idx = n - L + j
                    g_j = tpl[j] * self.dt_buf[idx] * (0.85 ** j)
                    nu_adj = -(self.innov_buf[idx] + d_base * self.dt_buf[idx] * 0.50)
                    inv_s = 1.0 / max(100.0, self.S_buf[idx])
                    num += g_j * nu_adj * inv_s
                    den += g_j * g_j * inv_s
                if num > 0.0 and den > 1e-12:
                    amp = num / den
                    if amp > 950.0:
                        glr = 0.5 * (num * num) / den
                        if glr > best_glr_ball:
                            best_glr_ball = glr

        # Convert ball GLR to calibrated probability P_ball (chi-sq threshold ~10.0)
        p_ball = _sigmoid((best_glr_ball - 10.0) * 0.48) if (active_feed and best_glr_ball > 0.0) else 0.0
        if active_feed and p_ball > 0.55:
            for idx in range(max(0, n - 3), n):
                self.ball_mask_buf[idx] = max(self.ball_mask_buf[idx], p_ball)

        # Willsky-Jones GLRT state update: when a ball impulse is confirmed, pull w_kf toward
        # rpm_raw so post-ball recovery innovations immediately return to ~0 (prevents overshoot!)
        if p_ball > 0.30:
            k_pull = min(0.85, K + 0.55 * p_ball)
            self.w_kf = max(0.0, wp + k_pull * innov)
        else:
            self.w_kf = w_kf_next

        # --- Hypothesis 2: Persistent Fault Step GLRT over 220-480 ms non-ball frames ---
        best_glr_fault = 0.0
        best_d_fault = 0.0
        if n >= 9:
            for L in (9, 13, min(n, self.win_len)):
                if L > n:
                    continue
                num_f = 0.0
                den_f = 0.0
                eff_frames = 0.0
                pos_frames = 0.0
                for idx in range(n - L, n):
                    w_nb = max(0.0, 1.0 - self.ball_mask_buf[idx])
                    if w_nb < 0.25:
                        continue
                    eff_frames += w_nb
                    g_f = 0.68 * self.dt_buf[idx]
                    inv_s = w_nb / max(100.0, self.S_buf[idx])
                    nu_neg = -self.innov_buf[idx]
                    nu_cap = max(-45.0, min(42.0, nu_neg))
                    num_f += g_f * nu_cap * inv_s
                    den_f += g_f * g_f * inv_s
                    if nu_cap > 2.0:
                        pos_frames += w_nb

                if eff_frames >= 6.5 and den_f > 1e-12 and (pos_frames / eff_frames) >= 0.56:
                    d_ml = num_f / den_f
                    if d_ml > 205.0:
                        glr_f = 0.5 * (num_f * num_f) / den_f
                        if glr_f > best_glr_fault:
                            best_glr_fault = glr_f
                            best_d_fault = min(1500.0, d_ml)

        p_fault_inst = _sigmoid((best_glr_fault - 8.5) * 0.45)
        if p_ball < 0.35:
            alpha_f = 1.0 - math.exp(-dt / 0.07)
            self.p_fault_s += alpha_f * (p_fault_inst - self.p_fault_s)
            if best_d_fault > 180.0:
                self.d_hat += (1.0 - math.exp(-dt / 0.20)) * (best_d_fault - self.d_hat)
            elif p_fault_inst < 0.15:
                self.d_hat *= math.exp(-dt / 0.35)
        p_fault = self.p_fault_s

        # Online calm noise variance update
        if p_ball < 0.20 and p_fault < 0.20 and abs(innov) < 110.0:
            est_r = max(15.0 ** 2, min(60.0 ** 2, innov * innov - max(0.0, S - R_use)))
            self.r_est_var += (1.0 - math.exp(-dt / 0.50)) * (est_r - self.r_est_var)

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.85:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": self.d_hat * p_fault,
            "b0_scale_hat": 1.0 - 0.35 * p_fault,
        }


# -----------------------------------------------------------------------------
# Algorithm 3: HMM_Duration (Explicit-Duration Hidden Markov Forward Filter)
# -----------------------------------------------------------------------------
class DecHMMDuration(BaseDecoupledDetector):
    """
    10-state explicit-duration Hidden Markov Forward Filter:
      0: Nominal (d = 0)
      1..4: Ball frame B1..B4 (finite 4-frame ~95ms pulse chain -> forced exit to Recovery)
      5..6: Recovery R1..R2 (~50 ms post-ball settling -> returns to Nominal, blocks Fault!)
      7..9: Fault ramp F1 -> F2 -> F3 (persistent fault; requires multi-frame sustained evidence)
    """

    name = "HMM_Duration"
    est_java_loc = 110
    est_ops_per_loop = 160
    ftc_feasibility = "Very Easy (<0.05 ms)"

    # State indices
    S0 = 0
    B1, B2, B3, B4 = 1, 2, 3, 4
    R1, R2 = 5, 6
    F1, F2, F3 = 7, 8, 9
    N_STATES = 10

    def __init__(self):
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        self.alpha = [0.0] * self.N_STATES
        self.alpha[self.S0] = 0.99
        self.alpha[self.F1] = 0.01
        self.w_kf = init_rpm
        self.P_kf = 225.0
        self.r_est_var = 15.0 ** 2
        self.d_fault_est = 410.0
        self.p_fault_regime = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.w_kf = rpm_raw
            self.P_kf = 225.0
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Clean 1-state nominal KF innovation (halves noise variance vs raw 1-step differencing!)
        a_nom = nominal_accel(self.w_kf, u_del, p_del)
        F = max(0.5, 1.0 - (dt / NOM_TAU_COAST if p_del <= 1e-4 else NOM_B0 * NOM_KV * dt))
        wp = max(0.0, self.w_kf + a_nom * dt)
        Q = (165.0 * dt) ** 2 + 16.0
        Pp = F * F * self.P_kf + Q
        R_use = max(15.0 ** 2, 1.18 * self.r_est_var)
        S_obs = Pp + R_use
        # y_drop > 0 when wheel slowed down MORE than nominal model
        y_drop = wp - rpm_raw

        # State-transition prediction (exact forward step)
        a = self.alpha
        pred = [0.0] * self.N_STATES
        p_ball_enter = 0.045 if active_feed else 0.002
        p_f_enter = 0.012

        # From S0 (Nominal)
        pred[self.S0] += a[self.S0] * (1.0 - p_ball_enter - p_f_enter)
        pred[self.B1] += a[self.S0] * p_ball_enter
        pred[self.F1] += a[self.S0] * p_f_enter

        # Explicit Ball Duration Chain: B1 -> B2 -> B3 -> B4 -> R1 (cannot jump to Fault!)
        pred[self.B2] += a[self.B1] * 0.85
        pred[self.R1] += a[self.B1] * 0.15

        pred[self.B3] += a[self.B2] * 0.78
        pred[self.R1] += a[self.B2] * 0.22

        pred[self.B4] += a[self.B3] * 0.55
        pred[self.R1] += a[self.B3] * 0.45

        pred[self.R1] += a[self.B4] * 1.00  # HARD duration cap at 4 frames (~96 ms)!

        # Recovery states R1 -> R2 -> S0 (or F3 if fault was already latched)
        pred[self.R2] += a[self.R1] * 0.90
        pred[self.S0] += a[self.R1] * 0.10

        pred[self.S0] += a[self.R2] * (1.0 - 0.25 * self.p_fault_regime)
        pred[self.F3] += a[self.R2] * (0.25 * self.p_fault_regime)

        # Persistent Fault Progression: F1 -> F2 -> F3 (requires consecutive persistent fault frames!)
        pred[self.F2] += a[self.F1] * 0.72
        pred[self.F1] += a[self.F1] * 0.12
        pred[self.S0] += a[self.F1] * 0.16

        pred[self.F3] += a[self.F2] * 0.72
        pred[self.F2] += a[self.F2] * 0.16
        pred[self.S0] += a[self.F2] * 0.12

        # F3 persistent fault (high self-loop, can also spawn a ball B1!)
        p_f_ball = 0.045 if active_feed else 0.001
        pred[self.F3] += a[self.F3] * (0.980 - p_f_ball)
        pred[self.B1] += a[self.F3] * p_f_ball
        pred[self.S0] += a[self.F3] * 0.020

        # State emission likelihoods (expected drop mu_j = d_j * dt)
        # Note: KF steady-state gain K ~ 0.30 attenuates persistent step innovations by ~0.72
        d_base = self.d_fault_est * self.p_fault_regime
        d_means = [
            0.0,                        # S0: Nominal
            1450.0 + d_base,            # B1: Ball entry
            2200.0 + d_base,            # B2: Ball peak
            1950.0 + d_base,            # B3: Ball sustain
            1100.0 + d_base,            # B4: Ball exit
            0.0 + d_base,               # R1: Recovery 1
            0.0 + d_base,               # R2: Recovery 2
            self.d_fault_est * 0.75,    # F1: Fault confirm 1
            self.d_fault_est * 0.75,    # F2: Fault confirm 2
            self.d_fault_est * 0.75,    # F3: Confirmed persistent fault
        ]
        extra_vars = [
            0.0,
            (550.0 * dt) ** 2,
            (650.0 * dt) ** 2,
            (650.0 * dt) ** 2,
            (550.0 * dt) ** 2,
            (320.0 * dt) ** 2,
            (250.0 * dt) ** 2,
            (210.0 * dt) ** 2,
            (210.0 * dt) ** 2,
            (220.0 * dt) ** 2,
        ]

        log_post = [0.0] * self.N_STATES
        for j in range(self.N_STATES):
            v_j = S_obs + extra_vars[j]
            err = y_drop - d_means[j] * dt
            z2 = min(16.0, (err * err) / v_j)
            ll = -0.5 * math.log(v_j) - 0.5 * z2
            log_post[j] = ll + math.log(max(1e-15, pred[j]))

        m_max = max(log_post)
        exps = [math.exp(lp - m_max) for lp in log_post]
        tot = sum(exps)
        self.alpha = [e / tot for e in exps]

        p_ball = self.alpha[self.B1] + self.alpha[self.B2] + self.alpha[self.B3] + self.alpha[self.B4]
        p_fault_raw = self.alpha[self.F3] + 0.35 * self.alpha[self.F2]

        # Update KF state (use soft mode-matched expected drop so KF tracks cleanly across balls!)
        d_exp_now = p_ball * 1800.0
        K = Pp / S_obs
        self.w_kf = max(0.0, (wp - d_exp_now * dt) + K * (rpm_raw - (wp - d_exp_now * dt)))
        self.P_kf = max(1.0, (1.0 - K) * Pp)

        # Hold fault regime smoothly across brief ball/recovery pulses
        if p_ball < 0.30 and (self.alpha[self.R1] + self.alpha[self.R2]) < 0.35:
            self.p_fault_regime += (1.0 - math.exp(-dt / 0.10)) * (p_fault_raw - self.p_fault_regime)
            if p_fault_raw > 0.20:
                d_obs = max(230.0, min(1400.0, (y_drop / max(dt, 0.010)) / 0.75))
                self.d_fault_est += (1.0 - math.exp(-dt / 0.25)) * (d_obs - self.d_fault_est)
            else:
                self.d_fault_est += (1.0 - math.exp(-dt / 0.60)) * (410.0 - self.d_fault_est)

        p_fault = max(self.alpha[self.F3], self.p_fault_regime)

        # Online calm noise tracker
        if p_ball < 0.25 and p_fault < 0.25 and abs(y_drop) < 120.0:
            est_r = max(15.0 ** 2, min(60.0 ** 2, y_drop * y_drop - max(0.0, S_obs - R_use)))
            self.r_est_var += (1.0 - math.exp(-dt / 0.50)) * (est_r - self.r_est_var)

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.85:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": self.d_fault_est * p_fault,
            "b0_scale_hat": 1.0 - 0.35 * p_fault,
        }


# -----------------------------------------------------------------------------
# Algorithm 4: MatchedFilter_Bayes (70 ms Ball Matched Filter + Slow Non-Ball Residual Test)
# -----------------------------------------------------------------------------
class DecMatchedFilterBayes(BaseDecoupledDetector):
    name = "MatchedFilter_Bayes"
    est_java_loc = 85
    est_ops_per_loop = 65
    ftc_feasibility = "Trivial (<0.02 ms)"

    def __init__(self):
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        self.w_prev = init_rpm
        self.prev_filt = init_rpm
        self.r_buf: List[float] = []       # 1-step drop [RPM] = (w_prev + a_nom*dt) - rpm_raw
        self.dt_buf: List[float] = []
        self.pb_hist: List[float] = []     # recent P_ball history for 2-frame causal lookback ball-exclusion
        self.r_est_var = 15.0 ** 2
        self.log_odds_ball = -5.2
        self.log_odds_fault = -6.0
        self.r_slow = 0.0
        self.ball_cooldown = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.w_prev = rpm_raw
            self.prev_filt = rpm_filt
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        a_nom = nominal_accel(self.prev_filt, u_del, p_del)
        y_drop = (self.w_prev + a_nom * dt) - rpm_raw
        self.r_buf.append(y_drop)
        self.dt_buf.append(dt)
        if len(self.r_buf) > 6:
            self.r_buf.pop(0)
            self.dt_buf.pop(0)

        R_use = max(15.0 ** 2, 1.25 * self.r_est_var)
        p_fault_cur = _sigmoid(self.log_odds_fault)
        d_base = max(0.0, self.r_slow) * p_fault_cur

        # --- Branch 1: 70 ms Empirical Ball-Pulse Matched Filter + Sequential Bayesian LLR ---
        m = len(self.r_buf)
        if m >= 3:
            w_mf = (0.55, 1.00, 0.90)
            mf_val = 0.0
            mf_dt = 0.0
            for j in range(3):
                val_j = self.r_buf[m - 3 + j] - d_base * self.dt_buf[m - 3 + j]
                mf_val += w_mf[j] * val_j
                mf_dt += w_mf[j] * self.dt_buf[m - 3 + j]
            var_mf = 1.55 * R_use + (330.0 * mf_dt) ** 2
        elif m == 2:
            mf_val = (self.r_buf[0] - d_base * self.dt_buf[0]) + (self.r_buf[1] - d_base * self.dt_buf[1])
            mf_dt = self.dt_buf[0] + self.dt_buf[1]
            var_mf = 2.0 * R_use + (330.0 * mf_dt) ** 2
        else:
            mf_val = self.r_buf[0] - d_base * self.dt_buf[0]
            mf_dt = self.dt_buf[0]
            var_mf = 2.25 * R_use + (330.0 * mf_dt) ** 2

        mu_ball_mf = 1900.0 * mf_dt
        llr_step = (mu_ball_mf / var_mf) * (mf_val - 0.56 * mu_ball_mf)
        llr_step = max(-5.0, min(6.0, llr_step))
        self.log_odds_ball = 0.50 * self.log_odds_ball + 0.50 * (-5.2) + llr_step
        self.log_odds_ball = max(-6.5, min(8.0, self.log_odds_ball))
        p_ball = _sigmoid(self.log_odds_ball) if active_feed else 0.0

        self.pb_hist.append(p_ball)
        if len(self.pb_hist) > 6:
            self.pb_hist.pop(0)

        if p_ball > 0.25 or (active_feed and mf_val > 65.0):
            self.ball_cooldown = 0.13
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        # --- Branch 2: Ball-Gated Slow Low-Pass Residual Test (2-frame lookback excludes ball onsets!) ---
        # Admit frame (k - 2) ONLY if NO ball occurred in [k-2, k-1, k] AND cooldown is clear!
        if m >= 4 and self.ball_cooldown <= 0.0 and max(self.pb_hist[-4:]) < 0.15:
            # 3-frame telescoped residual ending at k-2 (cancels internal encoder noise!)
            y_tel = self.r_buf[m - 4] + self.r_buf[m - 3] + self.r_buf[m - 2]
            dt_tel = self.dt_buf[m - 4] + self.dt_buf[m - 3] + self.dt_buf[m - 2]
            r_tel = max(-450.0, min(1300.0, y_tel / max(dt_tel, 0.030)))
            alpha_s = 1.0 - math.exp(-dt / 0.22)
            self.r_slow += alpha_s * (r_tel - self.r_slow)

            # Accurate variance of EWMA of 3-frame telescoped residual (accounts for 3-frame overlap)
            sig2_tel = (2.0 * R_use) / (max(dt_tel, 0.030) ** 2) + 120.0 ** 2
            sig2_rslow = max(130.0 ** 2, sig2_tel * 0.45)
            mu_f = 340.0
            llr_f = (mu_f / sig2_rslow) * (self.r_slow - 0.62 * mu_f) * (dt / 0.024)
            llr_f = max(-1.2, min(1.4, llr_f))
            self.log_odds_fault = max(-6.5, min(7.0, self.log_odds_fault + llr_f))
        p_fault = _sigmoid(self.log_odds_fault)

        # Online calm noise floor (fast adaptation for 3x noise)
        if p_ball < 0.20 and p_fault < 0.20 and self.ball_cooldown <= 0.0 and abs(y_drop) < 150.0:
            est_r = max(15.0 ** 2, min(60.0 ** 2, (y_drop * y_drop) / 2.25))
            self.r_est_var += (1.0 - math.exp(-dt / 0.55)) * (est_r - self.r_est_var)

        self.w_prev = rpm_raw
        self.prev_filt = rpm_filt

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.88:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": max(0.0, self.r_slow) * p_fault,
            "b0_scale_hat": 1.0 - 0.35 * p_fault,
        }


# -----------------------------------------------------------------------------
# Algorithm 5: MMAE_KalmanBank (4 Parallel Kalman Filters: Nominal / Ball / Friction / Half-Gain)
# -----------------------------------------------------------------------------
class DecMMAEKalmanBank(BaseDecoupledDetector):
    """
    4-Model Multiple-Model Adaptive Estimation (MMAE) Kalman Bank:
      KF0: Nominal           (b0_scale=1.00, d=0)
      KF1: Ball-Load         (b0_scale=1.00, d=d_ball + d_fault_base)
      KF2: Extra-Friction    (b0_scale=1.00, d_f ~ +670 RPM/s [+0.15u], online tracked)
      KF3: Half-Gain         (b0_scale=0.55, d_f ~ +350 RPM/s, online tracked)
    Posterior weights give P_ball = w1, P_fault = w2 + w3, AND continuous (b0_scale_hat, d_hat)!
    """

    name = "MMAE_KalmanBank"
    est_java_loc = 140
    est_ops_per_loop = 210
    ftc_feasibility = "Very Easy (<0.06 ms)"

    def __init__(self):
        self.d_ball_nom = 1950.0
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        # Posterior weights [Nominal, Ball, Friction+0.15, HalfGain 0.55*b0]
        self.w_prob = [0.980, 0.010, 0.005, 0.005]
        # 4 scalar RPM states & variances
        self.x = [init_rpm] * 4
        self.P = [225.0] * 4
        # Online slow drag estimates inside KF2 (friction) and KF3 (half-gain)
        self.d2 = 620.0   # ~ +0.14 u
        self.d3 = 380.0   # ~ +0.085 u
        self.p_fault_regime = 0.0
        self.b0_scale_hat = 1.0
        self.d_hat = 0.0
        self.ball_age = 0.0
        self.r_est_var = 15.0 ** 2
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.x = [rpm_raw] * 4
            self.P = [225.0] * 4
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # Markov-regularized MMAE prior transition (keeps parallel bank responsive without locking at 0)
        lam01 = 1.8 if active_feed else 0.12
        lam02 = 0.015
        lam03 = 0.015
        lam10 = 11.5 if self.ball_age < 0.11 else 26.0
        lam_f0 = 0.25
        lam_f1 = 1.5 if active_feed else 0.04

        p01 = 1.0 - math.exp(-lam01 * dt)
        p02 = 1.0 - math.exp(-lam02 * dt)
        p03 = 1.0 - math.exp(-lam03 * dt)
        p00 = max(1e-4, 1.0 - p01 - p02 - p03)

        p10 = 1.0 - math.exp(-lam10 * dt)
        p11 = max(1e-4, 1.0 - p10)

        pf0 = 1.0 - math.exp(-lam_f0 * dt)
        pf1 = 1.0 - math.exp(-lam_f1 * dt)
        pff = max(1e-4, 1.0 - pf0 - pf1 - 0.01)

        # Transition rows: from i -> to j
        Pi = (
            (p00, p01, p02, p03),          # from Nominal
            (p10, p11, 1e-4, 1e-4),        # from Ball -> exits back to Nominal (never into Fault!)
            (pf0, pf1, pff, 0.01),         # from Friction
            (pf0, pf1, 0.01, pff),         # from Half-Gain
        )

        # Prior predicted weights + soft IMM-style state mixing for KF1 (so Ball KF tracks current wheel speed)
        c = [0.0] * 4
        for j in range(4):
            c[j] = max(1e-12, sum(Pi[i][j] * self.w_prob[i] for i in range(4)))

        x_in = [0.0] * 4
        P_in = [0.0] * 4
        for j in range(4):
            xm = sum((Pi[i][j] * self.w_prob[i] / c[j]) * self.x[i] for i in range(4))
            pm = sum((Pi[i][j] * self.w_prob[i] / c[j]) * (self.P[i] + (self.x[i] - xm) ** 2) for i in range(4))
            x_in[j] = xm
            P_in[j] = pm

        R_use = max(15.0 ** 2, 1.18 * self.r_est_var)
        b0_scales = (1.00, 1.00, 1.00, 0.55)
        q_stds = (160.0, 640.0, 210.0, 220.0)
        # Ball model operates on top of current non-ball fault deficit if faulted
        d_base = self.d_hat * self.p_fault_regime
        d_loads = (0.0, self.d_ball_nom + d_base, self.d2, self.d3)

        log_lik = [0.0] * 4
        x_upd = [0.0] * 4
        P_upd = [0.0] * 4
        innovs = [0.0] * 4
        S_vals = [R_use] * 4

        for j in range(4):
            xm = x_in[j]
            b0_j = NOM_B0 * b0_scales[j]
            if p_del <= 1e-4:
                a_mot = -xm / NOM_TAU_COAST
                F = max(0.5, 1.0 - dt / NOM_TAU_COAST)
            else:
                # For KF1 (Ball) when faulted, use estimated b0_scale_hat so post-fault balls match!
                if j == 1 and self.p_fault_regime > 0.5:
                    b0_j = NOM_B0 * self.b0_scale_hat
                a_mot = b0_j * (u_del - (NOM_KS + NOM_KV * xm))
                F = max(0.5, 1.0 - b0_j * NOM_KV * dt)

            xp = max(0.0, xm + (a_mot - d_loads[j]) * dt)
            Q = (q_stds[j] * dt) ** 2 + 16.0
            Pp = F * F * P_in[j] + Q
            innov = rpm_raw - xp
            S = Pp + R_use
            innovs[j] = innov
            S_vals[j] = S

            z2 = min(20.0, (innov * innov) / S)
            log_lik[j] = -0.5 * math.log(S) - 0.5 * z2
            K = Pp / S
            x_upd[j] = max(0.0, xp + K * innov)
            P_upd[j] = max(1.0, (1.0 - K) * Pp)

        # Posterior weights
        scores = [log_lik[j] + math.log(c[j]) for j in range(4)]
        m_max = max(scores)
        exps = [math.exp(s - m_max) for s in scores]
        tot = sum(exps)
        self.w_prob = [e / tot for e in exps]
        self.x = x_upd
        self.P = P_upd

        p_ball = self.w_prob[1]
        if p_ball > 0.40:
            self.ball_age += dt
        else:
            self.ball_age = max(0.0, self.ball_age - 2.0 * dt)

        p_fault_inst = self.w_prob[2] + self.w_prob[3]

        # Track fault parameters on non-ball frames only
        if p_ball < 0.25:
            self.p_fault_regime += (1.0 - math.exp(-dt / 0.08)) * (p_fault_inst - self.p_fault_regime)
            # Adapt d2 (friction mode) and d3 (half-gain mode) gently when active
            if self.w_prob[2] > 0.15:
                d2_obs = max(250.0, min(1400.0, self.d2 - innovs[2] / max(dt, 0.012)))
                self.d2 += (1.0 - math.exp(-dt / 0.22)) * (d2_obs - self.d2)
            else:
                self.d2 += (1.0 - math.exp(-dt / 0.6)) * (620.0 - self.d2)

            if self.w_prob[3] > 0.15:
                d3_obs = max(120.0, min(1100.0, self.d3 - innovs[3] / max(dt, 0.012)))
                self.d3 += (1.0 - math.exp(-dt / 0.22)) * (d3_obs - self.d3)
            else:
                self.d3 += (1.0 - math.exp(-dt / 0.6)) * (380.0 - self.d3)

            # Continuous posterior-weighted physical parameter estimates (excluding transient ball mode!)
            w_nb = max(1e-6, self.w_prob[0] + self.w_prob[2] + self.w_prob[3])
            w0n = self.w_prob[0] / w_nb
            w2n = self.w_prob[2] / w_nb
            w3n = self.w_prob[3] / w_nb
            b0_target = w0n * 1.00 + w2n * 1.00 + w3n * 0.55
            d_target = w0n * 0.0 + w2n * self.d2 + w3n * self.d3
            alpha_p = 1.0 - math.exp(-dt / 0.12)
            self.b0_scale_hat += alpha_p * (b0_target - self.b0_scale_hat)
            self.d_hat += alpha_p * (d_target - self.d_hat)

        p_fault = max(p_fault_inst, self.p_fault_regime)

        # Online calm noise variance (fast adaptation on 3x noise)
        if p_ball < 0.30 and p_fault < 0.25 and (innovs[0] > -95.0 or self.w_prob[0] > 0.65):
            est_r = max(15.0 ** 2, min(60.0 ** 2, innovs[0] ** 2 - max(0.0, S_vals[0] - R_use)))
            self.r_est_var += (1.0 - math.exp(-dt / 0.45)) * (est_r - self.r_est_var)

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.90:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": self.d_hat,
            "b0_scale_hat": self.b0_scale_hat,
            "w_prob": list(self.w_prob),
        }


# -----------------------------------------------------------------------------
# Algorithm 6: BOCPD (Bayesian Online Changepoint Detection — Adams & MacKay)
# -----------------------------------------------------------------------------
class DecBOCPD(BaseDecoupledDetector):
    """
    Bayesian Online Changepoint Detection (Adams & MacKay 2007) on acceleration residual
    y_t = a_nom - a_obs [RPM/s].
    Run-length posterior P(r_t | y_{1:t}) cleanly separates:
      - Short anomalous runs (r in 1..4 frames, mean > 1050 RPM/s) -> P_ball
      - Persistent anomalous runs (r >= 9 frames [>215ms], mean > 260 RPM/s) -> P_fault!
    """

    name = "BOCPD"
    est_java_loc = 135
    est_ops_per_loop = 380
    ftc_feasibility = "Easy (<0.12 ms)"

    def __init__(self, r_max: int = 32):
        self.r_max = r_max
        self.hazard = 1.0 / 26.0  # expected regime duration ~26 frames (~620 ms)
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        # Normal-known-variance conjugate sufficient stats for each run length r = 0..r_max
        self.R_prob = np.zeros(self.r_max + 1, dtype=np.float64)
        self.R_prob[0] = 1.0
        self.mu = np.zeros(self.r_max + 1, dtype=np.float64)
        self.prec = np.full(self.r_max + 1, 1.0 / (950.0 ** 2), dtype=np.float64)
        self.w_prev = init_rpm
        self.prev_filt = init_rpm
        self.drop_buf: List[float] = []
        self.dt_buf: List[float] = []
        self.r_est_var = 15.0 ** 2
        self.p_fault_s = 0.0
        self.d_hat = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        if not self.initialized or dt <= 1e-4:
            self.w_prev = rpm_raw
            self.prev_filt = rpm_filt
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        a_nom = nominal_accel(self.prev_filt, u_del, p_del)
        y_drop = (self.w_prev + a_nom * dt) - rpm_raw
        self.drop_buf.append(y_drop)
        self.dt_buf.append(dt)
        if len(self.drop_buf) > 3:
            self.drop_buf.pop(0)
            self.dt_buf.pop(0)

        # 3-frame telescoped model acceleration residual (cancels internal encoder noise -> 3.3x cleaner!)
        dt_tel = sum(self.dt_buf)
        y_accel = sum(self.drop_buf) / max(dt_tel, 0.015)

        R_use = max(15.0 ** 2, 1.18 * self.r_est_var)
        # Exact variance of k-frame telescoped residual + effective sample factor (overlap = len(drop_buf))
        k_ov = len(self.drop_buf)
        sig2_obs = (2.0 * R_use) / (max(dt_tel, 0.015) ** 2) + 160.0 ** 2
        # Account for 3-frame overlap in precision update so BOCPD is never overconfident!
        tau_obs = 1.0 / (sig2_obs * max(1.0, 0.72 * k_ov))

        # 1. Predictive probability for each run length r = 0..r_max
        pred_var = (1.0 / self.prec) + sig2_obs
        diff = y_accel - self.mu
        z2 = np.minimum(18.0, (diff * diff) / pred_var)
        log_pred = -0.5 * np.log(pred_var) - 0.5 * z2
        log_pred -= np.max(log_pred)
        pred_lik = np.exp(log_pred)

        # 2. Growth & Changepoint probabilities
        R_new = np.zeros(self.r_max + 1, dtype=np.float64)
        growth = self.R_prob * pred_lik * (1.0 - self.hazard)
        cp_mass = float(np.sum(self.R_prob * pred_lik * self.hazard))

        R_new[0] = cp_mass
        R_new[1 : self.r_max] = growth[0 : self.r_max - 1]
        R_new[self.r_max] = growth[self.r_max - 1] + growth[self.r_max]
        tot = float(np.sum(R_new))
        if tot > 1e-18:
            R_new /= tot
        else:
            R_new[0] = 1.0

        # 3. Conjugate posterior updates for each run length
        mu_new = np.zeros(self.r_max + 1, dtype=np.float64)
        prec_new = np.zeros(self.r_max + 1, dtype=np.float64)
        mu_new[0] = 0.0
        prec_new[0] = 1.0 / (950.0 ** 2)

        for r in range(1, self.r_max):
            p_old = self.prec[r - 1]
            p_n = p_old + tau_obs
            prec_new[r] = p_n
            mu_new[r] = (p_old * self.mu[r - 1] + tau_obs * y_accel) / p_n

        w_a = growth[self.r_max - 1]
        w_b = growth[self.r_max]
        if w_a + w_b > 1e-18:
            p_old_m = (w_a * self.prec[self.r_max - 1] + w_b * self.prec[self.r_max] * 0.92) / (w_a + w_b)
            mu_old_m = (w_a * self.mu[self.r_max - 1] + w_b * self.mu[self.r_max]) / (w_a + w_b)
        else:
            p_old_m = self.prec[self.r_max - 1]
            mu_old_m = self.mu[self.r_max - 1]
        prec_new[self.r_max] = p_old_m + tau_obs
        mu_new[self.r_max] = (p_old_m * mu_old_m + tau_obs * y_accel) / prec_new[self.r_max]

        self.R_prob = R_new
        self.mu = mu_new
        self.prec = prec_new

        # 4. Run-Length Decoupled Posteriors!
        # Short high-amplitude runs (r in 1..6) -> Ball Impulse!
        # Long persistent elevated runs (r >= 10, > 240 ms) -> Mechanism Fault!
        d_base = self.d_hat * self.p_fault_s
        p_ball_mass = 0.0
        for r in range(1, 7):
            std_r = 1.0 / math.sqrt(self.prec[r])
            z_b = (self.mu[r] - (1000.0 + 0.85 * d_base)) / max(140.0, std_r)
            p_ball_mass += float(self.R_prob[r]) * _sigmoid(2.0 * z_b)
        p_ball = min(1.0, p_ball_mass * 1.15) if active_feed else 0.0

        p_fault_mass = 0.0
        d_fault_num = 0.0
        for r in range(10, self.r_max + 1):
            std_r = 1.0 / math.sqrt(self.prec[r])
            # Segment mean persistently above 195 RPM/s (covers F3 dead battery ~300 RPM/s cleanly!)
            z_f = (self.mu[r] - 195.0) / max(55.0, std_r)
            pf_r = float(self.R_prob[r]) * _sigmoid(2.4 * z_f)
            p_fault_mass += pf_r
            d_fault_num += pf_r * max(0.0, min(1450.0, float(self.mu[r])))

        if p_ball < 0.30:
            self.p_fault_s += (1.0 - math.exp(-dt / 0.08)) * (p_fault_mass - self.p_fault_s)
            if p_fault_mass > 0.25:
                self.d_hat += (1.0 - math.exp(-dt / 0.20)) * ((d_fault_num / p_fault_mass) - self.d_hat)
            else:
                self.d_hat *= math.exp(-dt / 0.40)
        p_fault = max(p_fault_mass, self.p_fault_s)

        # Online calm noise floor
        if p_ball < 0.20 and p_fault < 0.20 and abs(y_drop) < 140.0:
            est_r = max(15.0 ** 2, min(60.0 ** 2, (y_drop * y_drop) / 2.25))
            self.r_est_var += (1.0 - math.exp(-dt / 0.55)) * (est_r - self.r_est_var)

        self.w_prev = rpm_raw
        self.prev_filt = rpm_filt

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.80:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": self.d_hat * p_fault,
            "b0_scale_hat": 1.0 - 0.35 * p_fault,
        }


# -----------------------------------------------------------------------------
# Algorithm 7: ParticleFilter_SMC (64-Particle Sequential Monte Carlo)
# -----------------------------------------------------------------------------
class DecParticleFilterSMC(BaseDecoupledDetector):
    """
    Lightweight 64-particle Sequential Monte Carlo estimating 4D hybrid state:
      [rpm_i, d_persist_i, alpha_gain_i, is_ball_i] (+ ball_age_i duration cap).
    Checks FTC 40 Hz Java CPU viability too!
    """

    name = "ParticleFilter_SMC"
    est_java_loc = 155
    est_ops_per_loop = 2200
    ftc_feasibility = "Viable (~0.35 ms Java; heavier)"

    def __init__(self, n_particles: int = 64, seed: int = 42):
        self.N = n_particles
        self.seed = seed
        self.linger_sec = 0.30
        self.reset()

    def reset(self, init_rpm: float = TARGET_RPM):
        self.rng = np.random.default_rng(self.seed)
        N = self.N
        self.rpm = np.full(N, init_rpm, dtype=np.float64) + self.rng.normal(0.0, 12.0, N)
        self.d_persist = np.zeros(N, dtype=np.float64)
        self.alpha_gain = np.ones(N, dtype=np.float64)
        self.is_ball = np.zeros(N, dtype=np.int8)
        self.ball_age = np.zeros(N, dtype=np.float64)
        self.fault_state = np.zeros(N, dtype=np.int8)  # 0=healthy, 1=faulted
        self.log_w = np.full(N, -math.log(N), dtype=np.float64)
        self.r_est_var = 15.0 ** 2
        self.p_fault_s = 0.0
        self.ball_cooldown = 0.0
        self.ball_armed = True
        self.fault_latched = False
        self.since_feed = 1e9
        self.initialized = False

    def update(self, rpm_raw, rpm_filt, u_del, p_del, target, feeding, dt):
        N = self.N
        if not self.initialized or dt <= 1e-4:
            self.rpm = np.full(N, rpm_raw, dtype=np.float64) + self.rng.normal(0.0, 12.0, N)
            self.initialized = True
            return False, 0.0, False, 0.0, {"d_hat": 0.0, "b0_scale_hat": 1.0}

        if feeding:
            self.since_feed = 0.0
        else:
            self.since_feed += dt
        active_feed = target > 0.0 and (feeding or self.since_feed < self.linger_sec)

        # 1. Regime transitions (vectorized across 64 particles)
        u_rand = self.rng.random(N)
        p_b_enter = (1.0 - math.exp(-1.45 * dt)) if active_feed else (1.0 - math.exp(-0.08 * dt))
        p_b_exit_norm = 1.0 - math.exp(-11.5 * dt)
        p_b_exit_late = 1.0 - math.exp(-28.0 * dt)

        enter_ball = (self.is_ball == 0) & (u_rand < p_b_enter)
        exit_prob = np.where(self.ball_age > 0.095, p_b_exit_late, p_b_exit_norm)
        exit_ball = (self.is_ball == 1) & (u_rand < exit_prob)
        self.is_ball[enter_ball] = 1
        self.ball_age[enter_ball] = 0.0
        self.is_ball[exit_ball] = 0
        self.ball_age[exit_ball] = 0.0
        self.ball_age[self.is_ball == 1] += dt

        # Fault regime jump-diffusion (ONLY from non-ball particles & outside ball cooldown!)
        u_f = self.rng.random(N)
        p_f_enter = (1.0 - math.exp(-0.032 * dt)) if self.ball_cooldown <= 0.0 else 0.0
        p_f_exit = 1.0 - math.exp(-0.22 * dt)
        enter_fault = (self.fault_state == 0) & (self.is_ball == 0) & (u_f < p_f_enter)
        exit_fault = (self.fault_state == 1) & (self.is_ball == 0) & (u_f < p_f_exit)
        if np.any(enter_fault):
            k_ef = int(np.sum(enter_fault))
            self.fault_state[enter_fault] = 1
            self.d_persist[enter_fault] = self.rng.uniform(240.0, 950.0, k_ef)
            gain_prop = np.where(
                self.rng.random(k_ef) < 0.5,
                self.rng.uniform(0.48, 0.72, k_ef),
                1.0,
            )
            self.alpha_gain[enter_fault] = gain_prop
        if np.any(exit_fault):
            self.fault_state[exit_fault] = 0
            self.d_persist[exit_fault] = 0.0
            self.alpha_gain[exit_fault] = 1.0

        # Small random walk on faulted particles (non-ball frames only)
        f_rw = (self.fault_state == 1) & (self.is_ball == 0)
        if np.any(f_rw):
            k_rw = int(np.sum(f_rw))
            self.d_persist[f_rw] = np.clip(
                self.d_persist[f_rw] + self.rng.normal(0.0, 70.0 * math.sqrt(dt), k_rw), 200.0, 1450.0
            )
            self.alpha_gain[f_rw] = np.clip(
                self.alpha_gain[f_rw] + self.rng.normal(0.0, 0.06 * math.sqrt(dt), k_rw), 0.45, 1.02
            )

        # 2. Propagate flywheel physics
        if p_del <= 1e-4:
            a_mot = -self.rpm / NOM_TAU_COAST
        else:
            a_mot = (NOM_B0 * self.alpha_gain) * (u_del - (NOM_KS + NOM_KV * self.rpm))

        d_ball_draw = np.where(
            self.is_ball == 1,
            np.clip(self.rng.normal(1950.0, 480.0, N), 1000.0, 3100.0),
            0.0,
        )
        proc_noise = self.rng.normal(0.0, 165.0 * dt + 3.5, N)
        self.rpm = np.maximum(0.0, self.rpm + (a_mot - self.d_persist - d_ball_draw) * dt + proc_noise)

        # 3. Measurement likelihood update
        R_use = max(15.0 ** 2, 1.25 * self.r_est_var)
        err = rpm_raw - self.rpm
        z2 = np.minimum(18.0, (err * err) / R_use)
        self.log_w += -0.5 * z2
        self.log_w -= np.max(self.log_w)
        w = np.exp(self.log_w)
        w /= np.sum(w)

        # 4. Posterior estimates
        p_ball = float(np.sum(w * self.is_ball))
        if p_ball > 0.30:
            self.ball_cooldown = 0.12
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)
        is_fault_p = (self.fault_state == 1).astype(np.float64)
        p_fault_inst = float(np.sum(w * is_fault_p))
        if p_ball < 0.30:
            self.p_fault_s += (1.0 - math.exp(-dt / 0.09)) * (p_fault_inst - self.p_fault_s)
        p_fault = max(p_fault_inst, self.p_fault_s)

        d_hat = float(np.sum(w * self.d_persist))
        alpha_hat = float(np.sum(w * self.alpha_gain))
        rpm_mean = float(np.sum(w * self.rpm))

        # Online calm noise floor (fast adaptation for 3x noise)
        if p_ball < 0.25 and p_fault < 0.25:
            innov0 = rpm_raw - rpm_mean
            if abs(innov0) < 140.0:
                est_r = max(15.0 ** 2, min(60.0 ** 2, innov0 * innov0))
                self.r_est_var += (1.0 - math.exp(-dt / 0.45)) * (est_r - self.r_est_var)

        # 5. Systematic resampling when ESS < 0.55 * N
        ess = 1.0 / float(np.sum(w * w))
        if ess < 0.55 * N:
            cdf = np.cumsum(w)
            cdf[-1] = 1.0
            u0 = float(self.rng.random()) / N
            positions = u0 + np.arange(N) / N
            idx = np.searchsorted(cdf, positions)
            self.rpm = self.rpm[idx] + self.rng.normal(0.0, 2.0, N)
            self.d_persist = self.d_persist[idx]
            self.alpha_gain = self.alpha_gain[idx]
            self.is_ball = self.is_ball[idx]
            self.ball_age = self.ball_age[idx]
            self.fault_state = self.fault_state[idx]
            self.log_w = np.full(N, -math.log(N), dtype=np.float64)

        ball_trig = False
        if active_feed:
            if self.ball_armed and p_ball > 0.90:
                self.ball_armed = False
                ball_trig = True
            elif not self.ball_armed and p_ball < 0.25:
                self.ball_armed = True
        else:
            self.ball_armed = True

        fault_trig = False
        if not self.fault_latched and p_fault > 0.85:
            self.fault_latched = True
            fault_trig = True
        elif self.fault_latched and p_fault < 0.25:
            self.fault_latched = False

        return ball_trig, p_ball, fault_trig, p_fault, {
            "d_hat": d_hat,
            "b0_scale_hat": alpha_hat,
        }


def make_decoupled_detectors() -> List[BaseDecoupledDetector]:
    return [
        DecIMM3Bayes(),
        DecGLRTWillskyJones(),
        DecHMMDuration(),
        DecMatchedFilterBayes(),
        DecMMAEKalmanBank(),
        DecBOCPD(),
        DecParticleFilterSMC(n_particles=64),
    ]


# =============================================================================
# 4. Part 2: Strictly Separated Controllers (Table A & Table B)
# =============================================================================
class CtrlSoftFSADriven(FSABaseController):
    """
    Generic Soft-FSA driven by any decoupled detector's P_ball:
    Continuously attenuates FSA excess histU by (1 - P_ball) during ball contact.
    Zero fault adaptation (used in Table A healthy ball-shot recovery benchmark).
    """

    def __init__(self, name: str, detector: BaseDecoupledDetector):
        self.name = name
        self.det = detector
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.det.reset(init_rpm)

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_ball, _, p_fault, _ = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt
        )

        u_eq_now = self.kS + self.kV * self.rpm_f + distU
        if p_ball > 0.05 and self.hist_u:
            decay = max(0.0, 1.0 - p_ball * min(1.0, dt / 0.072))
            for k in range(len(self.hist_u)):
                if self.hist_u[k] > u_eq_now:
                    self.hist_u[k] = u_eq_now + decay * (self.hist_u[k] - u_eq_now)
        wPred = self._predict_rpm(self.rpm_f, distU, excess_scale=(1.0 - 0.48 * p_ball))
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)
        u_eff = out * vComp / NOM_V_NOM
        u_hist = (
            u_eq_now + (1.0 - 0.85 * p_ball) * (u_eff - u_eq_now)
            if u_eff > u_eq_now
            else u_eff
        )
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {"rpm_f": self.rpm_f, "wPred": wPred, "p_ball": p_ball, "p_fault": p_fault}


class CtrlFaultAdaptFFBoostDeRate(FSABaseController):
    """
    FaultAdapt_FFBoost_DeRate (Tuna's exact idea: "ff yukarı çekme gibi hareketler"):
    - Uses IMM3_Bayes strictly decoupled P_ball and P_fault.
    - On P_ball: soft (1 - P_ball) FSA buffer scaling for fast, low-overshoot ball recovery.
    - On P_fault: smoothly boosts feedforward u_ff via learned persistent residual u_bias_hat,
      AND smoothly de-rates FSA horizon L_eff -> ~0.15*L_ctrl (and scales b0_hat down) so
      FSA stops hallucinating phantom acceleration and eliminates the 1.0<->0.0 limit cycle!
    """

    name = "FaultAdapt_FFBoost_DeRate"

    def __init__(self):
        self.det = DecIMM3Bayes()
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.det.reset(init_rpm)
        self.u_ff_boost = 0.0     # learned persistent 12V-equivalent FF boost [u]
        self.p_fault_smooth = 0.0
        self.ball_cooldown = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_ball, _, p_fault, est = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt
        )

        # Smooth fault confidence (never drops abruptly during a post-fault ball shot)
        if p_ball < 0.30:
            self.p_fault_smooth += (1.0 - math.exp(-dt / 0.06)) * (p_fault - self.p_fault_smooth)
        pf = self.p_fault_smooth

        if p_ball > 0.30:
            self.ball_cooldown = 0.12
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        # Learn persistent FF boost u_ff_boost cleanly ONLY when P_fault is rising & not in a ball pulse!
        # Two synergistic drivers:
        #  1) Feedforward jump from IMM3's estimated persistent acceleration deficit d_hat / b0
        #  2) Direct closed-loop integral trim on steady-state speed error (bumpless, eliminates residual!)
        meas_err = target - self.rpm_f
        if pf > 0.35 and self.ball_cooldown <= 0.0:
            # Physics-informed target boost from d_hat, refined by slow steady-state error integration
            u_from_d = est["d_hat"] / NOM_B0
            if self.u_ff_boost < 0.70 * u_from_d:
                # Fast initial FF lift ("FF yukarı çekme") when fault first hits!
                self.u_ff_boost += (1.0 - math.exp(-dt / 0.14)) * (0.85 * u_from_d - self.u_ff_boost)
            # Fine steady-state error integral trim (handles any b0 gain loss OR dead battery exact V drop!)
            k_trim = 0.0038 * pf
            self.u_ff_boost = max(0.0, min(0.32, self.u_ff_boost + k_trim * meas_err * dt))
        elif pf < 0.15:
            self.u_ff_boost *= math.exp(-dt / 0.50)

        # Effective equilibrium u (including learned FF boost)
        distU_i = (self.kI * self.integ) * vComp / NOM_V_NOM
        u_boost_eff = pf * self.u_ff_boost
        distU_total = distU_i + u_boost_eff

        # Smoothly de-rate FSA horizon & b0 as P_fault rises -> kills phantom-accel limit cycle!
        # When pf = 0 (healthy): exact full FSA (horizon = L_ctrl + tau_f, b0 = NOM_B0)
        # When pf = 1 (faulted): horizon smoothly de-rates to 0.18*(L_ctrl+tau_f) and b0_eff = 0.65*b0
        orig_b0 = self.b0
        self.b0 = NOM_B0 * (1.0 - 0.35 * pf)
        horizon_eff = (self.L_ctrl + self.tau_f) * (1.0 - 0.82 * pf)

        u_eq_now = self.kS + self.kV * self.rpm_f + distU_total
        if p_ball > 0.05 and self.hist_u:
            decay = max(0.0, 1.0 - p_ball * min(1.0, dt / 0.055))
            for k in range(len(self.hist_u)):
                if self.hist_u[k] > u_eq_now:
                    self.hist_u[k] = u_eq_now + decay * (self.hist_u[k] - u_eq_now)

        wPred = self._predict_rpm(
            self.rpm_f,
            distU_total,
            excess_scale=(1.0 - 0.65 * p_ball),
            horizon_override=horizon_eff,
        )
        self.b0 = orig_b0

        # Compute control output with boosted FF!
        if self.integ_tgt is None or abs(target - self.integ_tgt) > self.iReset:
            self.integ = 0.0
        self.integ_tgt = target
        iTerm = self.kI * self.integ
        err = target - wPred
        ff = (self.kS + self.kV * target + u_boost_eff) * (NOM_V_NOM / vComp)
        # Slightly soften quadratic gain under deep fault to prevent bang-bang chatter under 50% b0
        kQ_eff = self.kQ * (1.0 - 0.50 * pf)
        quad = kQ_eff * err * abs(err)
        out = min(1.0, max(0.0, ff + self.kP * err + quad + iTerm))

        # Standard I-term update (still bounded)
        if (
            self.kI != 0.0
            and abs(meas_err) < self.iZone
            and not (out >= 1.0 and meas_err > 0.0)
            and not (out <= 0.0 and meas_err < 0.0)
        ):
            self.integ = max(-0.10 / abs(self.kI), min(0.10 / abs(self.kI), self.integ + meas_err * dt))

        u_eff = out * vComp / NOM_V_NOM
        u_hist = (
            u_eq_now + (1.0 - p_ball) * (u_eff - u_eq_now)
            if u_eff > u_eq_now
            else u_eff
        )
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {
            "rpm_f": self.rpm_f,
            "wPred": wPred,
            "p_ball": p_ball,
            "p_fault": pf,
            "u_ff_boost": u_boost_eff,
        }


class CtrlMMAEAdaptiveFSA(FSABaseController):
    """
    MMAE_AdaptiveFSA:
    Uses MMAE_KalmanBank's posterior (P_ball, P_fault, b0_scale_hat, d_hat) directly
    in both Feedforward AND FSA prediction, plus slow non-ball steady-state trim.
    """

    name = "MMAE_AdaptiveFSA"

    def __init__(self):
        self.det = DecMMAEKalmanBank()
        super().__init__()

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.det.reset(init_rpm)
        self.u_trim = 0.0
        self.ball_cooldown = 0.0

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        u_del, p_del = self._get_delayed_cmd(NOM_L_PLANT)
        _, p_ball, _, p_fault, est = self.det.update(
            rpm_raw, self.rpm_f, u_del, p_del, target, feeding, dt
        )

        b0_scale_hat = max(0.45, min(1.05, est["b0_scale_hat"]))
        d_hat = max(0.0, est["d_hat"])
        b0_hat = NOM_B0 * b0_scale_hat

        if p_ball > 0.30:
            self.ball_cooldown = 0.12
        else:
            self.ball_cooldown = max(0.0, self.ball_cooldown - dt)

        # Direct physics FF compensation from Kalman bank: d_u = d_hat / b0_hat
        u_bank_ff = min(0.28, (d_hat / max(1800.0, b0_hat)) * p_fault)

        # Slow fine-trim to absorb exact b0 mismatch (e.g., 0.50 vs 0.55) or dead battery V drop
        meas_err = target - self.rpm_f
        if p_fault > 0.35 and self.ball_cooldown <= 0.0:
            self.u_trim = max(-0.08, min(0.18, self.u_trim + 0.0022 * p_fault * meas_err * dt))
        elif p_fault < 0.15:
            self.u_trim *= math.exp(-dt / 0.50)

        u_ff_extra = max(0.0, min(0.32, u_bank_ff + self.u_trim))
        distU_i = (self.kI * self.integ) * vComp / NOM_V_NOM
        distU_total = distU_i + u_ff_extra

        # Use posterior b0_hat directly inside FSA predictor, with mild horizon softening under high fault
        orig_b0 = self.b0
        self.b0 = b0_hat
        horizon_eff = (self.L_ctrl + self.tau_f) * (1.0 - 0.50 * p_fault)

        u_eq_now = self.kS + self.kV * self.rpm_f + distU_total
        if p_ball > 0.05 and self.hist_u:
            decay = max(0.0, 1.0 - p_ball * min(1.0, dt / 0.055))
            for k in range(len(self.hist_u)):
                if self.hist_u[k] > u_eq_now:
                    self.hist_u[k] = u_eq_now + decay * (self.hist_u[k] - u_eq_now)

        wPred = self._predict_rpm(
            self.rpm_f,
            distU_total,
            excess_scale=(1.0 - 0.65 * p_ball),
            horizon_override=horizon_eff,
        )
        self.b0 = orig_b0

        if self.integ_tgt is None or abs(target - self.integ_tgt) > self.iReset:
            self.integ = 0.0
        self.integ_tgt = target
        iTerm = self.kI * self.integ
        err = target - wPred
        ff = (self.kS + self.kV * target + u_ff_extra) * (NOM_V_NOM / vComp)
        kQ_eff = self.kQ * (1.0 - 0.45 * p_fault)
        out = min(1.0, max(0.0, ff + self.kP * err + kQ_eff * err * abs(err) + iTerm))

        if (
            self.kI != 0.0
            and abs(meas_err) < self.iZone
            and not (out >= 1.0 and meas_err > 0.0)
            and not (out <= 0.0 and meas_err < 0.0)
        ):
            self.integ = max(-0.10 / abs(self.kI), min(0.10 / abs(self.kI), self.integ + meas_err * dt))

        u_eff = out * vComp / NOM_V_NOM
        u_hist = (
            u_eq_now + (1.0 - p_ball) * (u_eff - u_eq_now)
            if u_eff > u_eq_now
            else u_eff
        )
        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {
            "rpm_f": self.rpm_f,
            "wPred": wPred,
            "p_ball": p_ball,
            "p_fault": p_fault,
            "b0_scale_hat": b0_scale_hat,
        }


def make_table_a_controllers() -> List[BaseController]:
    return [
        FSABaseController(),
        CtrlSoftFSADriven("IMM3_SoftFSA", DecIMM3Bayes()),
        CtrlSoftFSADriven("GLRT_SoftFSA", DecGLRTWillskyJones()),
        CtrlSoftFSADriven("MMAE_SoftFSA", DecMMAEKalmanBank()),
        CtrlSoftFSADriven("MatchedBayes_SoftFSA", DecMatchedFilterBayes()),
        CtrlEventFSA("LateShotDet_EventFSA", DetShotDetector(), recovery_sec=0.065),
        CtrlClassicalSIMCPI(),
    ]


def make_table_b_controllers() -> List[BaseController]:
    return [
        FSABaseController(),
        CtrlFaultAdaptFFBoostDeRate(),
        CtrlMMAEAdaptiveFSA(),
        CtrlDelayedESOFSA(),
    ]


# =============================================================================
# 5. Intuitive Engineering Metric Helpers (Recovery Time ms, etc.)
# =============================================================================
def compute_ball_recovery_times(
    ts_loop: np.ndarray,
    rpm_filt_loop: np.ndarray,
    w_true_sub: np.ndarray,
    pulses: List[Tuple[float, float, float, float]],
    target: float = TARGET_RPM,
    tol_rpm: float = 20.0,
    last_ball_window_s: float = 0.900,
) -> Tuple[List[float], List[float], float, float, int, int]:
    """
    Compute intuitive Recovery Time (ms) from physical ball contact t_onset until
    |rpm - target| <= 20 RPM (and stays settled).
    Returns:
      - rec_filt_ms: list of recovery times (ms) using rpm_filt for all 4 balls
      - rec_true_ms: list of recovery times (ms) using w_true for all 4 balls
      - ball4_filt_ms: uncensored Ball-4 recovery time on rpm_filt (up to last_ball_window_s)
      - ball4_true_ms: uncensored Ball-4 recovery time on w_true (up to last_ball_window_s)
      - unrec_before_next: count of inter-ball gaps (Balls 1..3) unrecovered by next ball (~205 ms)
      - total_interball: count of inter-ball gaps checked (3 per 4-ball burst)
    """
    rec_filt_ms: List[float] = []
    rec_true_ms: List[float] = []
    unrec_before_next = 0
    total_interball = 0
    n_balls = len(pulses)
    n_sub = len(w_true_sub)

    for b_idx, p in enumerate(pulses):
        t_on = p[0]
        is_last = b_idx == (n_balls - 1)
        t_end = min(float(ts_loop[-1]), t_on + last_ball_window_s) if is_last else pulses[b_idx + 1][0]
        win_ms = (t_end - t_on) * 1000.0

        # --- 1) rpm_filt recovery time (loop samples) ---
        mask_dip = (ts_loop >= t_on + 0.030) & (ts_loop <= min(t_end, t_on + 0.145))
        dip_idxs = np.where(mask_dip)[0]
        if len(dip_idxs) == 0:
            rec_f = win_ms
        else:
            min_i = int(dip_idxs[np.argmin(rpm_filt_loop[dip_idxs])])
            cand_idxs = np.where((ts_loop >= ts_loop[min_i]) & (ts_loop <= t_end))[0]
            rec_f = None
            for idx_k in cand_idxs:
                if abs(rpm_filt_loop[idx_k] - target) <= tol_rpm:
                    t_chk_end = min(t_end, float(ts_loop[idx_k]) + 0.060) if is_last else t_end
                    tail = np.where((ts_loop >= ts_loop[idx_k]) & (ts_loop <= t_chk_end))[0]
                    if len(tail) > 0 and np.all(np.abs(rpm_filt_loop[tail] - target) <= tol_rpm + 10.0):
                        rec_f = (float(ts_loop[idx_k]) - t_on) * 1000.0
                        break
            if rec_f is None:
                rec_f = win_ms
        rec_filt_ms.append(rec_f)

        # --- 2) w_true recovery time (1 ms exact physical settling) ---
        i_dip0 = min(n_sub - 1, int(round((t_on + 0.030) * 1000.0)))
        i_dip1 = min(n_sub, int(round(min(t_end, t_on + 0.145) * 1000.0)))
        i_end = min(n_sub, int(round(t_end * 1000.0)))
        if i_dip1 <= i_dip0:
            rec_t = win_ms
        else:
            i_min = i_dip0 + int(np.argmin(w_true_sub[i_dip0:i_dip1]))
            rec_t = None
            for i_k in range(i_min, i_end):
                if abs(w_true_sub[i_k] - target) <= tol_rpm:
                    i_tail_end = min(i_end, i_k + 55) if is_last else i_end
                    if np.all(np.abs(w_true_sub[i_k:i_tail_end] - target) <= tol_rpm + 5.0):
                        rec_t = float(i_k) - t_on * 1000.0
                        break
            if rec_t is None:
                rec_t = win_ms
        rec_true_ms.append(rec_t)

        if not is_last:
            total_interball += 1
            if rec_t >= win_ms - 1.0:
                unrec_before_next += 1

    return rec_filt_ms, rec_true_ms, rec_filt_ms[-1], rec_true_ms[-1], unrec_before_next, total_interball


# =============================================================================
# 6. Main Benchmark Driver (Part 1 + Part 2A + Part 2B)
# =============================================================================
def run_all(n_bursts: int = 40, calm_sec: float = 120.0, n_fault_trials: int = 25):
    t_all0 = time.time()
    empirical_pulses = load_empirical_pulses()
    print(f"Loaded {len(empirical_pulses)} empirically fitted Q14/Q25 ball pulses.")

    dt_sub = 0.001
    burst_dur = 2.4
    ts_sub_burst = np.arange(int(round(burst_dur / dt_sub)) + 1) * dt_sub
    ts_sub_calm = np.arange(int(round(calm_sec / dt_sub)) + 1) * dt_sub

    fault_dur = 4.6
    ts_sub_fault = np.arange(int(round(fault_dur / dt_sub)) + 1) * dt_sub

    # -------------------------------------------------------------------------
    # Pre-generate paired datasets for Healthy Scenarios (S0, S2, S3)
    # -------------------------------------------------------------------------
    healthy_data: Dict[str, Dict] = {}
    for s_idx, cfg in enumerate(HEALTHY_SCENARIOS):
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

    # -------------------------------------------------------------------------
    # Pre-generate paired datasets for 4 Mechanism Faults (F1..F4)
    # Episode: 0.70s healthy -> fault injects -> 1.5s SS recovery watch -> 4-ball burst under fault!
    # -------------------------------------------------------------------------
    fault_data: Dict[str, List] = {}
    nom_cfg = HEALTHY_SCENARIOS[0]
    for f_idx, fcfg in enumerate(FAULTS):
        rng = np.random.default_rng(20269000 + f_idx * 500)
        trials = []
        for _ in range(n_fault_trials):
            ts_l = sample_loop_schedule(rng, fault_dur, nom_cfg)
            n_l = generate_encoder_noise(rng, ts_l, 1.0)
            v_n_l = rng.normal(0.0, 0.06, size=len(ts_l))
            t_fault = 0.70 + float(rng.uniform(-0.04, 0.04))
            t_first_ball = 2.30 + float(rng.uniform(-0.03, 0.03))
            pulses = sample_ball_pulses(rng, empirical_pulses, t_first_ball, BURST_SPACING_S, n_balls=4)
            ball_times = [p[0] for p in pulses]

            # Baseline battery profile (overridden dynamically when dead_battery=True after t_fault)
            f_sc = ScenarioConfig(
                name=fcfg.name, v_start=fcfg.v_start, v_end=fcfg.v_end, v_noise_std=0.06
            )
            vt_s, vm_l = generate_battery_profile(rng, ts_sub_fault, ts_l, f_sc, is_burst=True, ball_times=ball_times)
            db_s = build_disturbance_array(ts_sub_fault, pulses)
            fd_l = (ts_l >= t_first_ball - 0.15) & (ts_l <= ball_times[-1] + 0.30)
            trials.append((ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses, t_fault, v_n_l))
        fault_data[fcfg.name] = trials

    # =========================================================================
    # PART 1: Benchmark 7 Decoupled Detection Algorithms
    # =========================================================================
    print("\n" + "=" * 88)
    print("PART 1: Benchmarking 7 Decoupled Detectors (P_ball vs P_fault)")
    print("=" * 88)
    t_p1 = time.time()

    # Generate shared Baseline_FSA traces for S0_Nominal, S2_Noise3x, and F1..F4
    base_ctrl = FSABaseController()
    base_healthy_traces: Dict[str, Dict] = {}
    for s_name in ("S0_Nominal", "S2_Noise3x"):
        hd = healthy_data[s_name]
        b_eps = []
        for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in hd["bursts"]:
            ep = run_episode_ext(base_ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
            b_eps.append((ts_l, ep, fd_l, pulses))
        ts_c, n_c, vt_c, vm_c, db_c, fd_c = hd["calm"]
        calm_ep = run_episode_ext(base_ctrl, ts_c, n_c, vt_c, vm_c, db_c, fd_c)
        base_healthy_traces[s_name] = {"bursts": b_eps, "calm": (ts_c, calm_ep)}

    base_fault_traces: Dict[str, List] = {}
    for fcfg in FAULTS:
        f_eps = []
        for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses, t_fault, v_n_l) in fault_data[fcfg.name]:
            ep = run_episode_ext(
                base_ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l,
                fault=fcfg, t_fault_onset=t_fault, v_noise_loop=v_n_l,
            )
            f_eps.append((ts_l, ep, fd_l, pulses, t_fault))
        base_fault_traces[fcfg.name] = f_eps

    part1_results: Dict[str, Dict] = {}
    for det in make_decoupled_detectors():
        det_rec: Dict = {
            "cpu_meta": {
                "est_java_loc": det.est_java_loc,
                "est_ops_per_loop": det.est_ops_per_loop,
                "ftc_feasibility": det.ftc_feasibility,
            },
            "healthy": {},
            "faults": {},
        }
        total_steps_timed = 0
        total_time_s = 0.0

        # 1A. Healthy scenarios (S0_Nominal, S2_Noise3x): Ball Recall/Lat/FA + Healthy-Burst False Faults!
        for s_name in ("S0_Nominal", "S2_Noise3x"):
            total_shots = 0
            det_shots = 0
            latencies_ms = []
            healthy_burst_false_faults = 0

            for (ts_l, ep, fd_l, pulses) in base_healthy_traces[s_name]["bursts"]:
                det.reset(TARGET_RPM)
                det_times = []
                max_pf_burst = 0.0
                t0_cpu = time.perf_counter()
                for i in range(len(ts_l)):
                    dt = float(ts_l[i] - ts_l[i - 1]) if i > 0 else 0.024
                    b_trig, p_b, f_trig, p_f, _ = det.update(
                        float(ep["rpm_raw_loop"][i]),
                        float(ep["rpm_filt_loop"][i]),
                        float(ep["u_del_loop"][i]),
                        float(ep["p_del_loop"][i]),
                        TARGET_RPM,
                        bool(fd_l[i]),
                        dt,
                    )
                    if b_trig:
                        det_times.append(float(ts_l[i]))
                    if ts_l[i] >= 0.20 and p_f > max_pf_burst:
                        max_pf_burst = p_f
                total_time_s += time.perf_counter() - t0_cpu
                total_steps_timed += len(ts_l)

                if max_pf_burst > 0.85:
                    healthy_burst_false_faults += 1

                # Match detections to true ball onsets within [-10ms, +175ms]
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
                        det_shots += 1
                        latencies_ms.append(max(0.0, best_lat * 1000.0))

            # 120s calm + driving run
            ts_c, calm_ep = base_healthy_traces[s_name]["calm"]
            det.reset(TARGET_RPM)
            fa_ball_calm = 0
            fa_fault_calm = 0
            for i in range(len(ts_c)):
                dt = float(ts_c[i] - ts_c[i - 1]) if i > 0 else 0.024
                b_trig, p_b, f_trig, p_f, _ = det.update(
                    float(calm_ep["rpm_raw_loop"][i]),
                    float(calm_ep["rpm_filt_loop"][i]),
                    float(calm_ep["u_del_loop"][i]),
                    float(calm_ep["p_del_loop"][i]),
                    TARGET_RPM,
                    True,
                    dt,
                )
                if ts_c[i] >= 1.0:
                    if b_trig:
                        fa_ball_calm += 1
                    if f_trig:
                        fa_fault_calm += 1

            eval_s = calm_sec - 1.0
            det_rec["healthy"][s_name] = {
                "ball_recall_pct": round(100.0 * det_shots / max(1, total_shots), 1),
                "ball_fa_per_100s": round(fa_ball_calm * 100.0 / eval_s, 2),
                "ball_med_lat_ms": round(float(np.median(latencies_ms)), 1) if latencies_ms else None,
                "healthy_burst_false_faults": int(healthy_burst_false_faults),
                "healthy_burst_total": int(n_bursts),
                "calm_false_faults_per_100s": round(fa_fault_calm * 100.0 / eval_s, 2),
            }

        # 1B. 4 Mechanism Fault Scenarios: Fault Detect Time (ms) + Post-Fault Ball Recall & Non-Ball FA!
        for fcfg in FAULTS:
            f_detect_times_ms = []
            f_detected = 0
            pre_fault_ball_fa = 0
            fault_quiet_ball_fa = 0
            fault_quiet_sec = 0.0
            pf_shots = 0
            pf_det_shots = 0
            pf_lats = []

            for (ts_l, ep, fd_l, pulses, t_fault) in base_fault_traces[fcfg.name]:
                det.reset(TARGET_RPM)
                t_det_fault = None
                ball_trigs = []
                t_first_ball = pulses[0][0]
                for i in range(len(ts_l)):
                    dt = float(ts_l[i] - ts_l[i - 1]) if i > 0 else 0.024
                    t_now = float(ts_l[i])
                    b_trig, p_b, f_trig, p_f, _ = det.update(
                        float(ep["rpm_raw_loop"][i]),
                        float(ep["rpm_filt_loop"][i]),
                        float(ep["u_del_loop"][i]),
                        float(ep["p_del_loop"][i]),
                        TARGET_RPM,
                        bool(fd_l[i]),
                        dt,
                    )
                    if t_now >= t_fault and t_now < t_first_ball - 0.05:
                        if t_det_fault is None and p_f > 0.85:
                            t_det_fault = (t_now - t_fault) * 1000.0
                    if t_now >= t_fault + 0.15 and t_now < t_first_ball - 0.15:
                        # During faulted quiet period (if armed), count false ball triggers
                        fault_quiet_sec += dt
                        if b_trig:
                            fault_quiet_ball_fa += 1
                    if b_trig and t_now >= t_first_ball - 0.05:
                        ball_trigs.append(t_now)
                    elif b_trig and t_now < t_fault:
                        pre_fault_ball_fa += 1

                if t_det_fault is not None:
                    f_detected += 1
                    f_detect_times_ms.append(t_det_fault)

                # Post-fault ball detection recall (on faulted plant)
                used_d = set()
                for p in pulses:
                    t_on = p[0]
                    pf_shots += 1
                    best_j = None
                    best_lat = 1e9
                    for j, td in enumerate(ball_trigs):
                        if j in used_d:
                            continue
                        lat = td - t_on
                        if -0.010 <= lat <= 0.175 and lat < best_lat:
                            best_lat = lat
                            best_j = j
                    if best_j is not None:
                        used_d.add(best_j)
                        pf_det_shots += 1
                        pf_lats.append(max(0.0, best_lat * 1000.0))

            det_rec["faults"][fcfg.name] = {
                "fault_detect_rate_pct": round(100.0 * f_detected / n_fault_trials, 1),
                "fault_detect_med_ms": round(float(np.median(f_detect_times_ms)), 1) if f_detect_times_ms else None,
                "post_fault_ball_recall_pct": round(100.0 * pf_det_shots / max(1, pf_shots), 1),
                "post_fault_ball_lat_ms": round(float(np.median(pf_lats)), 1) if pf_lats else None,
            }

        det_rec["cpu_meta"]["python_us_per_step"] = round(
            (total_time_s / max(1, total_steps_timed)) * 1e6, 1
        )
        part1_results[det.name] = det_rec
        s0 = det_rec["healthy"]["S0_Nominal"]
        s2 = det_rec["healthy"]["S2_Noise3x"]
        f1 = det_rec["faults"]["F1_BeltSlip40"]["fault_detect_med_ms"]
        f2 = det_rec["faults"]["F2_ExtraFriction"]["fault_detect_med_ms"]
        f3 = det_rec["faults"]["F3_DeadBatHighR"]["fault_detect_med_ms"]
        f4 = det_rec["faults"]["F4_OneMotor50"]["fault_detect_med_ms"]
        print(
            f"  {det.name:<19} | S0 Ball: {s0['ball_recall_pct']:5.1f}% {s0['ball_med_lat_ms'] or 0:4.1f}ms FA={s0['ball_fa_per_100s']:4.1f} | "
            f"S2 Ball: {s2['ball_recall_pct']:5.1f}% FA={s2['ball_fa_per_100s']:4.1f} | "
            f"BurstFF={s0['healthy_burst_false_faults']}/{n_bursts} ({s2['healthy_burst_false_faults']}/{n_bursts}) | "
            f"Fault ms F1={f1} F2={f2} F3={f3} F4={f4}"
        )

    print(f"Part 1 completed in {time.time() - t_p1:.1f}s")

    # =========================================================================
    # PART 2A: Table A — Healthy Mechanism: Ball-Shot Recovery (NO faults!)
    # =========================================================================
    print("\n" + "=" * 88)
    print("PART 2A: Healthy Mechanism Ball-Shot Recovery (S0_Nominal, S2_Noise3x, S3_HeavySag)")
    print("=" * 88)
    t_p2a = time.time()
    table_a_results: Dict[str, Dict] = {}

    for cfg in HEALTHY_SCENARIOS:
        hd = healthy_data[cfg.name]
        table_a_results[cfg.name] = {}
        ts_c, n_c, vt_c, vm_c, db_c, fd_c = hd["calm"]

        for ctrl in make_table_a_controllers():
            all_rec_filt = []
            all_rec_true = []
            b4_rec_filt = []
            b4_rec_true = []
            unrec_205 = 0
            tot_interball = 0
            b2_signed = []
            max_ovs = []
            in_win = 0
            tot_shots = 0

            for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses) in hd["bursts"]:
                ep = run_episode_ext(ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l)
                w_sub = ep["w_true_sub"]

                rf, rt, b4f, b4t, unrec, n_ib = compute_ball_recovery_times(
                    ts_l, ep["rpm_filt_loop"], w_sub, pulses, last_ball_window_s=0.900
                )
                all_rec_filt.extend(rf)
                all_rec_true.extend(rt)
                b4_rec_filt.append(b4f)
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

            calm_ep = run_episode_ext(ctrl, ts_c, n_c, vt_c, vm_c, db_c, fd_c)
            cm = ts_c >= 2.0
            calm_pow_std = float(np.std(calm_ep["pow_loop"][cm]))

            table_a_results[cfg.name][ctrl.name] = {
                "rec_time_filt_med_ms": round(float(np.median(all_rec_filt)), 1),
                "rec_time_true_med_ms": round(float(np.median(all_rec_true)), 1),
                "rec_time_full_filt_ms": round(float(np.median(b4_rec_filt)), 1),
                "rec_time_full_true_ms": round(float(np.median(b4_rec_true)), 1),
                "unrec_at_205ms_pct": round(100.0 * unrec_205 / max(1, tot_interball), 1),
                "overshoot_mean_rpm": round(float(np.mean(max_ovs)), 1),
                "ball2_err_signed_rpm": round(float(np.mean(b2_signed)), 1),
                "pct_in_safe_window": round(100.0 * in_win / max(1, tot_shots), 1),
                "calm_pow_std": round(calm_pow_std, 4),
            }
        print(f"  Completed Table A scenario: {cfg.name}")

    print(f"Part 2A completed in {time.time() - t_p2a:.1f}s")

    # =========================================================================
    # PART 2B: Table B — Mechanism Fault Recovery (SEPARATE from Ball-Shot table!)
    # =========================================================================
    print("\n" + "=" * 88)
    print("PART 2B: Mechanism Fault Recovery (F1..F4)")
    print("=" * 88)
    t_p2b = time.time()
    table_b_results: Dict[str, Dict] = {}

    for fcfg in FAULTS:
        table_b_results[fcfg.name] = {}
        for ctrl in make_table_b_controllers():
            det_times_ms = []
            ss_errs = []
            pow_p2ps = []
            post_rec_true = []
            post_rec_filt = []
            post_b4_true = []
            post_b4_filt = []
            post_unrec = 0
            post_ib = 0
            in_win = 0
            tot_shots = 0

            for (ts_l, n_l, vt_s, vm_l, db_s, fd_l, pulses, t_fault, v_n_l) in fault_data[fcfg.name]:
                ep = run_episode_ext(
                    ctrl, ts_l, n_l, vt_s, vm_l, db_s, fd_l,
                    fault=fcfg, t_fault_onset=t_fault, v_noise_loop=v_n_l,
                )
                w_sub = ep["w_true_sub"]
                t_b0 = pulses[0][0]

                # 1. Fault detect time (for controllers with P_fault)
                pf_arr = ep["p_fault_loop"]
                idx_after = np.where((ts_l >= t_fault) & (ts_l < t_b0 - 0.05) & (pf_arr > 0.85))[0]
                if len(idx_after) > 0:
                    det_times_ms.append((float(ts_l[idx_after[0]]) - t_fault) * 1000.0)

                # 2. Steady-state RPM error over [t_fault + 0.80, t_fault + 1.45]
                i_ss0 = min(len(w_sub) - 1, int(round((t_fault + 0.80) * 1000.0)))
                i_ss1 = min(len(w_sub), int(round((t_fault + 1.45) * 1000.0)))
                ss_errs.append(float(np.mean(w_sub[i_ss0:i_ss1] - TARGET_RPM)))

                # 3. Limit-cycle oscillation check: peak-to-peak pow over [t_fault + 0.60, t_fault + 1.45]
                m_lc = (ts_l >= t_fault + 0.60) & (ts_l <= t_fault + 1.45)
                if np.any(m_lc):
                    p_seg = ep["pow_loop"][m_lc]
                    pow_p2ps.append(float(np.max(p_seg) - np.min(p_seg)))

                # 4. Post-fault 4-ball burst recovery (1.5s clear window after Ball 4!) & ±64.3 safe window
                rf, rt, b4f, b4t, unrec, n_ib = compute_ball_recovery_times(
                    ts_l, ep["rpm_filt_loop"], w_sub, pulses, last_ball_window_s=1.500
                )
                post_rec_filt.extend(rf)
                post_rec_true.extend(rt)
                post_b4_filt.append(b4f)
                post_b4_true.append(b4t)
                post_unrec += unrec
                post_ib += n_ib

                for p in pulses:
                    idx_c = min(len(w_sub) - 1, int(round(p[0] * 1000.0)))
                    err_c = float(w_sub[idx_c] - TARGET_RPM)
                    tot_shots += 1
                    if abs(err_c) <= SAFE_WINDOW_RPM:
                        in_win += 1

            mean_p2p = float(np.mean(pow_p2ps)) if pow_p2ps else 0.0
            table_b_results[fcfg.name][ctrl.name] = {
                "fault_detect_med_ms": round(float(np.median(det_times_ms)), 1) if det_times_ms else None,
                "fault_detect_rate_pct": round(100.0 * len(det_times_ms) / n_fault_trials, 1),
                "ss_rpm_err": round(float(np.mean(ss_errs)), 1),
                "pow_p2p": round(mean_p2p, 3),
                "limit_cycle": bool(mean_p2p > 0.35),
                "post_fault_rec_full_true_ms": round(float(np.median(post_b4_true)), 1),
                "post_fault_rec_full_filt_ms": round(float(np.median(post_b4_filt)), 1),
                "post_fault_unrec_205_pct": round(100.0 * post_unrec / max(1, post_ib), 1),
                "pct_in_safe_window": round(100.0 * in_win / max(1, tot_shots), 1),
            }
        print(f"  Completed Table B fault: {fcfg.name}")

    print(f"Part 2B completed in {time.time() - t_p2b:.1f}s")

    # =========================================================================
    # Save Structured Results JSON
    # =========================================================================
    out_path = os.path.join(SCRIPT_DIR, "decoupled_results.json")
    payload = {
        "meta": {
            "n_healthy_bursts": n_bursts,
            "healthy_shots_per_scenario": n_bursts * 4,
            "calm_sec": calm_sec,
            "n_fault_trials": n_fault_trials,
            "post_fault_shots_per_fault": n_fault_trials * 4,
            "target_rpm": TARGET_RPM,
            "burst_spacing_ms": int(round(BURST_SPACING_S * 1000)),
            "safe_window_rpm": SAFE_WINDOW_RPM,
            "recovery_tol_rpm": 20.0,
            "runtime_sec": round(time.time() - t_all0, 1),
            "fault_defs": {f.name: f.desc for f in FAULTS},
        },
        "part1_detectors": part1_results,
        "part2_table_a_healthy_balls": table_a_results,
        "part2_table_b_fault_recovery": table_b_results,
    }
    with open(out_path, "w") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved structured results to: {out_path} (total runtime {payload['meta']['runtime_sec']}s)")

    print_clean_tables(payload)


def print_clean_tables(payload: Dict):
    print("\n" + "=" * 112)
    print("PART 1A: BALL DETECTION (S0_Nominal | S2_Noise3x | Avg Post-Fault Recall | CPU Cost)")
    print("=" * 112)
    print(
        f"{'Algorithm':<19} | {'S0 Rec':>6} {'S0 Lat':>6} {'S0 FA':>6} | "
        f"{'S2 Rec':>6} {'S2 Lat':>6} {'S2 FA':>6} | {'FaultRec':>8} | {'LOC':>4} {'Ops':>5} {'Py µs':>6} {'FTC Viability'}"
    )
    print("-" * 112)
    for name, r in payload["part1_detectors"].items():
        s0 = r["healthy"]["S0_Nominal"]
        s2 = r["healthy"]["S2_Noise3x"]
        f_rec = float(np.mean([fv["post_fault_ball_recall_pct"] for fv in r["faults"].values()]))
        c = r["cpu_meta"]
        l0 = f"{s0['ball_med_lat_ms']:.0f}ms" if s0["ball_med_lat_ms"] is not None else "—"
        l2 = f"{s2['ball_med_lat_ms']:.0f}ms" if s2["ball_med_lat_ms"] is not None else "—"
        print(
            f"{name:<19} | {s0['ball_recall_pct']:5.1f}% {l0:>6} {s0['ball_fa_per_100s']:6.1f} | "
            f"{s2['ball_recall_pct']:5.1f}% {l2:>6} {s2['ball_fa_per_100s']:6.1f} | {f_rec:7.1f}% | "
            f"{c['est_java_loc']:4d} {c['est_ops_per_loop']:5d} {c['python_us_per_step']:6.1f} {c['ftc_feasibility']}"
        )

    print("\n" + "=" * 112)
    print("PART 1B: MECHANISM FAULT DETECTION (Detect Time ms to P_fault>0.85 | Healthy-Burst False Faults | Calm FF/100s)")
    print("=" * 112)
    print(
        f"{'Algorithm':<19} | {'F1 Slip':>9} | {'F2 Fric':>9} | {'F3 DeadB':>9} | {'F4 1Mot':>9} | "
        f"{'S0 BurstFF':>10} | {'S2 BurstFF':>10} | {'CalmFF/100s':>11}"
    )
    print("-" * 112)
    for name, r in payload["part1_detectors"].items():
        def _fmt_f(fk):
            fd = r["faults"][fk]
            if fd["fault_detect_med_ms"] is None:
                return "   MISS  "
            return f"{fd['fault_detect_med_ms']:5.0f}ms({fd['fault_detect_rate_pct']:2.0f}%)" if fd["fault_detect_rate_pct"] < 100 else f"{fd['fault_detect_med_ms']:6.0f}ms "

        s0 = r["healthy"]["S0_Nominal"]
        s2 = r["healthy"]["S2_Noise3x"]
        print(
            f"{name:<19} | {_fmt_f('F1_BeltSlip40'):>9} | {_fmt_f('F2_ExtraFriction'):>9} | "
            f"{_fmt_f('F3_DeadBatHighR'):>9} | {_fmt_f('F4_OneMotor50'):>9} | "
            f"{s0['healthy_burst_false_faults']:>4}/{s0['healthy_burst_total']:<5} | "
            f"{s2['healthy_burst_false_faults']:>4}/{s2['healthy_burst_total']:<5} | "
            f"{s0['calm_false_faults_per_100s']:4.1f} / {s2['calm_false_faults_per_100s']:4.1f}"
        )

    print("\n" + "=" * 108)
    print("PART 2 — TABLE A: HEALTHY MECHANISM BALL-SHOT RECOVERY (NO FAULTS MIXED IN)")
    print("=" * 108)
    for s_name, ctrls in payload["part2_table_a_healthy_balls"].items():
        print(f"\n--- {s_name} ---")
        print(
            f"{'Controller':<22} | {'Rec(full)':>9} | {'Unrec@205':>9} | "
            f"{'Overshoot':>9} | {'B2 Err':>8} | {'%±64.3':>7} | {'Chatter':>8}"
        )
        print("-" * 88)
        for cname, m in ctrls.items():
            rec_s = f">{890}ms" if m["rec_time_full_true_ms"] >= 890 else f"{m['rec_time_full_true_ms']:.0f}ms"
            print(
                f"{cname:<22} | {rec_s:>9} | "
                f"{m['unrec_at_205ms_pct']:8.1f}% | {m['overshoot_mean_rpm']:+8.1f} | "
                f"{m['ball2_err_signed_rpm']:+8.1f} | {m['pct_in_safe_window']:6.1f}% | {m['calm_pow_std']:8.4f}"
            )

    print("\n" + "=" * 108)
    print("PART 2 — TABLE B: MECHANISM FAULT RECOVERY (SEPARATE FROM BALL-SHOT TABLE)")
    print("=" * 108)
    for fname, ctrls in payload["part2_table_b_fault_recovery"].items():
        print(f"\n--- {fname} ({payload['meta']['fault_defs'][fname]}) ---")
        print(
            f"{'Controller':<26} | {'Det Time':>9} | {'SS Err':>8} | {'LimitCyc(p2p)':>14} | "
            f"{'PostF Rec':>10} | {'%±64.3':>7}"
        )
        print("-" * 88)
        for cname, m in ctrls.items():
            dt_s = f"{m['fault_detect_med_ms']:.0f}ms" if m["fault_detect_med_ms"] is not None else "N/A"
            lc_s = f"{'YES' if m['limit_cycle'] else 'NO':<3} ({m['pow_p2p']:.2f})"
            pf_rec = (
                "STUCK>1.5s"
                if m["post_fault_rec_full_true_ms"] >= 1480
                else f"{m['post_fault_rec_full_true_ms']:.0f}ms"
            )
            print(
                f"{cname:<26} | {dt_s:>9} | {m['ss_rpm_err']:+7.1f} | {lc_s:>14} | "
                f"{pf_rec:>10} | {m['pct_in_safe_window']:6.1f}%"
            )


if __name__ == "__main__":
    run_all(n_bursts=40, calm_sec=120.0, n_fault_trials=25)
