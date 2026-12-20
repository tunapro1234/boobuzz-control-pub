#!/usr/bin/env python3
"""
Experiment 3: Exact Benefit of an Upstream Beam-Break / ToF Sensor
on the Calibrated FTC 25577 Flywheel Plant (S0_Nominal & S2_Noise3x).

Reuses the exact paired N=40 4-ball bursts (205 ms gap @ 1403 RPM, L_plant=38 ms,
dt=24 ms +/- jitter) and 120 s calm cruise from exp2_zero_overshoot_and_oracle.py.
"""

import json
import os
import sys
import time
from typing import Dict, List

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from sim_benchmark import (
    NOM_KQ,
    NOM_L_PLANT,
    NOM_V_MAX,
    NOM_V_MIN,
    NOM_V_NOM,
    SAFE_WINDOW_RPM,
    TARGET_RPM,
    BaseController,
    CtrlClassicalSIMCPI,
    FSABaseController,
    build_disturbance_array,
    generate_battery_profile,
    generate_encoder_noise,
    sample_ball_pulses,
    sample_loop_schedule,
)

from decoupled_benchmark import (
    HEALTHY_SCENARIOS,
    DecHMMDuration,
    compute_ball_recovery_times,
    load_empirical_pulses,
)

from exp2_zero_overshoot_and_oracle import (
    CtrlOracleBallKnow,
    CtrlWriteStampFSA,
    run_episode_oracle_aware,
)


class CtrlBeamBreakFSA(FSABaseController):
    """
    Causal Beam-Break / ToF Sensor-Assisted WriteStamp FSA (kQ * 0.30).

    Strictly causal & realistic:
      - Sensor sits `lead_s` upstream of flywheel contact (0, 40, 55, or 60 ms).
      - Digital input is polled ONLY at control loop timestamps `t_now` (24 ms +/- jitter),
        so a ball crossing the beam at `t_trig = t_onset - lead_s` is latched on the
        first loop `t_now >= t_trig` (realistic 0..24 ms polling latency!).
      - Sensor NEVER knows random per-ball pulse area, duration, skew, or true RPM;
        it ONLY uses the latched rising-edge time `t_seen` and a fixed nominal contact
        duration (`dur_nom = 0.078 s`) + LPF lag (`tau_f = 0.028 s`).

    Unified physical rule:
      - Estimated contact window: `t_c0 = t_seen + lead_s - 0.012`, `t_c1 = t_c0 + dur_nom`.
      - `pre_kick=False` (`BeamBreak_0ms`):
          Zero pre-kick; sets `p_ball = 1.0` for WriteStamp during `[t_seen, t_c1 + tau_f]`
          (same `alpha = 0.65` as `HMM_WriteStamp`, isolating 0 ms detection latency only).
      - `pre_kick=True` (`BeamBreak_40ms`, `BeamBreak_55ms`, `BeamBreak_60ms`):
          Fires pre-emptive `pow = 1.0` kick while `(t_now - t_seen < dur_nom)` AND
          `(t_now + L_plant < t_c1)` (at most 1 ball-duration of kick, stopping before
          motor torque arrives past ball exit), while WriteStamp discounts the fraction of
          each command arriving during `[t_c0, t_c1 + tau_f]` (`alpha = 0.85`).
    """

    def __init__(
        self,
        name: str,
        lead_s: float,
        pre_kick: bool = True,
        kq_scale: float = 0.30,
        alpha_ws: float = 0.85,
        dur_nom: float = 0.078,
        preboost_guard_rpm: float = 40.0,
    ):
        self.name = name
        self.lead_s = lead_s
        self.pre_kick = pre_kick
        self.kq_scale = kq_scale
        self.alpha_ws = alpha_ws
        self.dur_nom = dur_nom
        self.preboost_guard_rpm = preboost_guard_rpm

        self.trig_times: List[float] = []
        self.next_trig_idx: int = 0
        self.active_events: List[float] = []
        self.t_now: float = 0.0
        self.l_plant: float = NOM_L_PLANT
        super().__init__()
        self.kQ = NOM_KQ * kq_scale

    def reset(self, init_rpm: float = TARGET_RPM, init_v: float = 11.5):
        super().reset(init_rpm, init_v)
        self.kQ = NOM_KQ * self.kq_scale
        self.next_trig_idx = 0
        self.active_events = []
        self.t_now = 0.0

    def set_oracle_context(
        self, d_ball_sub, v_true_sub=None, fault=None, t_fault_onset=1e9, l_plant=NOM_L_PLANT
    ):
        # Extract ONLY physical ball-entry times (beam-break edges); discard d_ball_sub!
        self.l_plant = l_plant
        if d_ball_sub is None or len(d_ball_sub) < 2:
            self.trig_times = []
        else:
            edges = np.where((d_ball_sub[1:] > 0.0) & (d_ball_sub[:-1] == 0.0))[0] + 1
            self.trig_times = [float(idx) * 0.001 - self.lead_s for idx in edges]
        self.next_trig_idx = 0
        self.active_events = []

    def set_oracle_step_state(self, t_now: float, w_true: float):
        # Causal wall-clock loop timestamp ONLY; w_true is strictly ignored!
        self.t_now = t_now

    def step(self, rpm_raw: float, v_meas: float, target: float, feeding: bool, dt: float):
        self._update_lpf(rpm_raw, dt)
        vComp = min(NOM_V_MAX, max(NOM_V_MIN, v_meas))
        distU = (self.kI * self.integ) * vComp / NOM_V_NOM

        # Poll digital beam-break sensor on this control loop (0..24 ms real sampling latency)
        while (
            self.next_trig_idx < len(self.trig_times)
            and self.t_now >= self.trig_times[self.next_trig_idx]
        ):
            self.active_events.append(self.t_now)
            self.next_trig_idx += 1

        self.active_events = [ts for ts in self.active_events if (self.t_now - ts) <= 0.25]

        p_ball_stamp = 0.0
        kick_active = False

        for t_seen in self.active_events:
            age = self.t_now - t_seen
            t_c0 = t_seen + self.lead_s - 0.012
            t_c1 = t_c0 + self.dur_nom

            if not self.pre_kick:
                # BeamBreak_0ms: exact 0 ms entry detection -> WriteStamp only during contact + LPF lag
                if self.t_now <= t_c1 + self.tau_f:
                    p_ball_stamp = 1.0
            else:
                # Command sent NOW arrives at flywheel over [t_arr0, t_arr1]
                t_arr0 = self.t_now + self.l_plant
                t_arr1 = t_arr0 + max(dt, 0.005)
                # WriteStamp discounts excess torque arriving during contact + LPF lag
                ov = max(0.0, min(t_arr1, t_c1 + self.tau_f) - max(t_arr0, t_c0))
                frac = ov / max(1e-6, t_arr1 - t_arr0)
                p_ball_stamp = max(p_ball_stamp, min(1.0, frac))

                # Pre-emptive kick: at most 1 ball duration, stopping before arrival exceeds ball exit
                if age < self.dur_nom and t_arr0 < t_c1:
                    kick_active = True

        wPred = self._predict_rpm(self.rpm_f, distU, excess_scale=1.0)
        out, vComp = self._compute_quad_pi(wPred, target, v_meas, dt)

        if kick_active and self.rpm_f < (target + self.preboost_guard_rpm):
            out = 1.0

        u_eff = out * vComp / NOM_V_NOM
        u_eq_now = self.kS + self.kV * self.rpm_f + distU
        if u_eff > u_eq_now:
            u_hist = u_eq_now + (1.0 - self.alpha_ws * p_ball_stamp) * (u_eff - u_eq_now)
        else:
            u_hist = u_eff

        self._push_hist(u_hist, out, dt)
        self._push_obs(u_eff, out, dt)
        return out, {
            "rpm_f": self.rpm_f,
            "wPred": wPred,
            "p_ball": p_ball_stamp,
            "p_fault": 0.0,
        }


def eval_controller_full(ctrl: BaseController, hd: Dict) -> Dict:
    all_rec_true = []
    b4_rec_true = []
    unrec_205 = 0
    tot_interball = 0
    b2_signed = []
    max_ovs = []
    max_drops = []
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
        i1_ov = min(len(w_sub), int(round((pulses[-1][0] + 0.45) * 1000.0)))
        i1_dr = min(len(w_sub), int(round((pulses[-1][0] + 0.25) * 1000.0)))
        max_ovs.append(max(0.0, float(np.max(w_sub[i0:i1_ov]) - TARGET_RPM)))
        max_drops.append(max(0.0, TARGET_RPM - float(np.min(w_sub[i0:i1_dr]))))

    ts_c, n_c, vt_c, vm_c, db_c, fd_c = hd["calm"]
    calm_ep = run_episode_oracle_aware(ctrl, ts_c, n_c, vt_c, vm_c, db_c, fd_c)
    cm = ts_c >= 2.0
    calm_pow_std = float(np.std(calm_ep["pow_loop"][cm]))
    calm_rpm_filt_std = float(np.std(calm_ep["rpm_filt_loop"][cm]))
    calm_w_true_std = float(np.std(calm_ep["w_true_loop"][cm]))

    return {
        "rec_time_all_med_ms": round(float(np.median(all_rec_true)), 1),
        "rec_time_full_med_ms": round(float(np.median(b4_rec_true)), 1),
        "unrec_at_205ms_pct": round(100.0 * unrec_205 / max(1, tot_interball), 1),
        "overshoot_mean_rpm": round(float(np.mean(max_ovs)), 1),
        "overshoot_p90_rpm": round(float(np.percentile(max_ovs, 90)), 1),
        "ball2_err_signed_rpm": round(float(np.mean(b2_signed)), 1),
        "max_burst_drop_mean_rpm": round(float(np.mean(max_drops)), 1),
        "max_burst_drop_med_rpm": round(float(np.median(max_drops)), 1),
        "pct_in_safe_window": round(100.0 * in_win / max(1, tot_shots), 1),
        "calm_rpm_filt_std": round(calm_rpm_filt_std, 2),
        "calm_w_true_std": round(calm_w_true_std, 2),
        "calm_pow_std": round(calm_pow_std, 4),
    }


def main():
    t0 = time.time()
    empirical_pulses = load_empirical_pulses()
    n_bursts = 40
    calm_sec = 120.0
    dt_sub = 0.001
    burst_dur = 2.4
    ts_sub_burst = np.arange(int(round(burst_dur / dt_sub)) + 1) * dt_sub
    ts_sub_calm = np.arange(int(round(calm_sec / dt_sub)) + 1) * dt_sub

    # Exact same paired Healthy datasets (S0_Nominal & S2_Noise3x) as exp2!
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
            vt_s, vm_l = generate_battery_profile(
                rng, ts_sub_burst, ts_l, cfg, is_burst=True, ball_times=ball_times
            )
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

    results = {}
    for s_name in ("S0_Nominal", "S2_Noise3x"):
        hd = healthy_data[s_name]
        results[s_name] = {}
        ctrls = [
            CtrlClassicalSIMCPI(),
            FSABaseController(),
            CtrlWriteStampFSA("HMM_WriteStamp (kQ*0.30)", DecHMMDuration(), alpha=0.65, kq_scale=0.30),
            CtrlOracleBallKnow("Oracle_BallKnow (kQ*0.30)", kq_scale=0.30),
            CtrlBeamBreakFSA(
                "BeamBreak_0ms (kQ*0.30)", lead_s=0.000, pre_kick=False, kq_scale=0.30, alpha_ws=0.65
            ),
            CtrlBeamBreakFSA(
                "BeamBreak_40ms (kQ*0.30)", lead_s=0.040, pre_kick=True, kq_scale=0.30, alpha_ws=0.85
            ),
            CtrlBeamBreakFSA(
                "BeamBreak_55ms (kQ*0.30)", lead_s=0.055, pre_kick=True, kq_scale=0.30, alpha_ws=0.85
            ),
            CtrlBeamBreakFSA(
                "BeamBreak_60ms (kQ*0.30)", lead_s=0.060, pre_kick=True, kq_scale=0.30, alpha_ws=0.85
            ),
        ]

        print(f"\n=== {s_name} ===")
        hdr = (
            f"{'Controller':<26} | {'Rec(full)':>9} | {'Rec(all)':>8} | {'Unrec@205':>9} | "
            f"{'Overshoot':>9} | {'B2 Err':>8} | {'MaxDrop':>8} | {'%±64.3':>7} | "
            f"{'RPM Jit':>8} | {'wTrueSd':>7} | {'PowStd':>7}"
        )
        print(hdr)
        print("-" * len(hdr))
        for c in ctrls:
            m = eval_controller_full(c, hd)
            results[s_name][c.name] = m
            print(
                f"{c.name:<26} | {m['rec_time_full_med_ms']:7.1f}ms | {m['rec_time_all_med_ms']:6.1f}ms | "
                f"{m['unrec_at_205ms_pct']:8.1f}% | {m['overshoot_mean_rpm']:+8.1f} | "
                f"{m['ball2_err_signed_rpm']:+8.1f} | {m['max_burst_drop_mean_rpm']:7.1f} | "
                f"{m['pct_in_safe_window']:6.1f}% | {m['calm_rpm_filt_std']:6.2f}RPM | "
                f"{m['calm_w_true_std']:5.2f}RPM | {m['calm_pow_std']:7.4f}"
            )

    out_path = os.path.join(SCRIPT_DIR, "exp3_beambreak_results.json")
    with open(out_path, "w") as f:
        json.dump({"runtime_sec": round(time.time() - t0, 1), "results": results}, f, indent=2)
    print(f"\nSaved to {out_path} in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
