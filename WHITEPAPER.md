# Boobuzz Control Stack — Engineering Whitepaper

> **Full Publication-Quality PDF:** [**`WHITEPAPER.pdf`**](WHITEPAPER.pdf) (9 pages, compiled from [`whitepaper/whitepaper.tex`](whitepaper/whitepaper.tex))
>
> **Live Interactive Labs (Custom CSV Upload Supported):**
> [Home](https://boobuzz.tunapro.xyz/) ·
> [Shooter Lab](https://boobuzz.tunapro.xyz/shooter/) ·
> [Turret Lab](https://boobuzz.tunapro.xyz/turret/) ·
> [Messi7 Shot Lab](https://boobuzz.tunapro.xyz/shot/) ·
> [Match Replay](https://boobuzz.tunapro.xyz/matches/) ·
> [Auto Studio](https://boobuzz.tunapro.xyz/auto/) ·
> [Engineering Docs](https://boobuzz.tunapro.xyz/docs/)

---

> **Honest Validation Status (2026-12-27)**
> - **Dec 19 competition-verified baseline:** Our 6-phase shooter autotuner, FSA+HMM flywheel controller, CR-servo turret cascade+DOB controller, and 3D RK4 ballistics table were verified on physical hardware in December 19 competition matches.
> - **As of 2026-12-27 (Hardware-Untested):** The December 24–27 upgrades shipped in this repository — `RecoveryFSA` default-ON (`1.0 s` confirm) & cold-spinup/moderate-deficit `pBall` fixes, `FsaTurretCore` C1 `Linear-Sqrt` + `TurretFfModel` BIC selection + `1.0 s` DOB saturation fault alert, `Messi7` 3-error robust `FIT_A` table, `AdaptiveEkf` 4-factor Limelight localizer, Total Recovery `Simple PIDF` fallbacks, and Tunar Stage 5 `FAULT_TEST` stages — have **NOT yet been tested on physical hardware**. They are currently validated on recorded competition replays and deterministic pure-Java desk simulations while we complete our new robot build.

---

## Executive Overview

This whitepaper documents the four standalone, open-source FTC control modules developed by **FTC Team #25577 ZAGANOS**. Every module separates pure-Java 8 control mathematics (zero Android/FTC SDK dependencies, zero external JSON libraries) from a thin drop-in FTC wrapper so the exact code verified on desktop runs unmodified on the REV Control Hub.

| Module | Core Algorithm | Dec 19 Match Baseline | Dec 27 Desk / Replay Verification | Pure-Java Suite |
|---|---|---|---|---:|
| [`shooter/`](shooter/README.md) | `FsaShooterCore`: FSA delay predictor + 10-state Erlang HMM (`BALL_INHIBIT_SEC = 0.45`) + `RecoveryFSA` (default ON, `1.0 s` confirm) + Total Recovery `Simple PIDF` | `167 ms` synthetic recovery vs `479–803 ms` Lambda PI; `-0.5` to `-10.7 RPM` across 126 qual shots down to `8.56 V` | `159.9 ms` burst recovery / `+6.5 RPM` ov (`59.2 ms` faster than Baseline FSA); cold-spinup 50% belt break repairs to `<= 4.7 RPM` | **42 / 42 PASS** |
| [`turret/`](turret/README.md) | `FsaTurretCore` + `TurretFfModel`: `LINEAR` vs `RATIONAL` BIC + Gall's Law + C1 `Linear-Sqrt` + 2-state ESO/DOB (`1.0 s` alert) + `Simple Pos PIDF` + DC & CR servo support | CR-servo cascade+DOB: `0.95–1.23 s` on `170°–217°` live steps, `0.00°–0.05°` overshoot | DC `90°` `0.439 s` / `0.00°` ov; CR `90°` `0.489 s` / `0.03°` ov (`50.3x` RATIONAL FF RMSE gain); 1-of-2 dead CR DOB `0.03°` vs PIDF `4.72°` | **50 / 50 PASS** |
| [`shot-engine/`](shot-engine/README.md) | `Messi7Engine` + `Messi7TableGen`: 3D RK4 + Hermite crossing + 3-error robust `FIT_A` table (`M7ST v1`, `524,656 B`) | 3D RK4 binary table (`M7`) verified in Dec 19 competition matches | Match MC (`±25 RPM, ±1.5°, ±2.0"`): **`91.26%`** (mid `97.21%`) vs M7 `88.37%`; Harsh MC: **`72.29%`** vs `69.89%`; `0.0018 ms` 3D SOTM | **16 / 16 PASS** |
| [`localizer/`](localizer/README.md) | `PoseGuard` + `AdaptiveEkf` + `EkfLocalizer`: 64-entry latency buffer, 3-ch adaptive Q (COAST/LOST, 80 ms impact, moving CUSUM), 4-factor adaptive Limelight R, 1-tag M3g heading freeze | `PoseGuard` + passive `LimelightPose` watcher logged across 24 sessions | `0.0000"` 60 ms latency err at 50 in/s; `+25"/+45°` moving CUSUM recovery to `0.53"/0.14°`; 1-tag heading freeze `dH = 0.00`; `0 NaN/Inf` over 10k steps | **19 / 19 PASS** |

---

## Rebuilding `WHITEPAPER.pdf` from Source

The LaTeX source in [`whitepaper/whitepaper.tex`](whitepaper/whitepaper.tex) is 100% self-contained and requires only a standard TeX Live installation (`pdflatex` + `tikz` + `tgheros`):

```bash
cd whitepaper
pdflatex -interaction=nonstopmode -halt-on-error whitepaper.tex
pdflatex -interaction=nonstopmode -halt-on-error whitepaper.tex
cp whitepaper.pdf ../WHITEPAPER.pdf
```
