<div align='center'>

# MERGEN

**Autonomous 2-axis laser defense turret powered by real-time YOLO computer vision and non-blocking TMC2208 stepper control.**

[![License](https://img.shields.io/badge/License-GPLv3-1C1C1E?style=flat-square)](LICENSE)

<br />

<img src='docs/hero.png' alt='MERGEN Hero' width='100%' />

</div>

---

## Capabilities

<p align='center'>
  <img src='docs/capabilities.png' alt='MERGEN Capabilities' width='100%' />
</p>

- **Dual Vision Modes** — GPU-accelerated custom `balloon.pt` YOLO tracker (`mergen.py`) and HSV red-contour fallback (`mergen_red_hud.py`) with manual exposure to eliminate motion blur.
- **EMA & Velocity Prediction** — `0.6 / 0.4` exponential smoothing with dead-reckoning motion prediction across up to 10 lost frames, plus `T` / `Space` multi-target cycling.
- **Non-Blocking Stepper Control** — Proportional TMC2208 step timing (`600–4000 µs`) driven via `micros()` timers without blocking UART reads.
- **500 ms Hardware Watchdog** — Automatically halts both stepper axes and pulls laser pin `11` `LOW` if serial telemetry drops.

---

## Architecture

<p align='center'>
  <img src='docs/architecture.png' alt='MERGEN Architecture' width='100%' />
</p>

```text
Mergen-Taret/
├── mergen.py                                # GPU YOLO tracker + retro digital OSD
├── mergen_red_hud.py                        # HSV red-contour fallback mode
├── balloon.pt                               # Custom trained YOLO weights
├── requirements.txt                         # Python dependencies
└── firmware/
    ├── mergen_turret/mergen_turret.ino      # TMC2208 stepper + 500ms watchdog firmware
    └── hardware_test/hardware_test.ino      # Axis & wiring verification sketch
```

---

## Quick Setup

### 1. Turret Firmware (Arduino)
1. Flash `firmware/mergen_turret/mergen_turret.ino` to the Arduino wired to TMC2208 X/Y drivers (`STEP_X=2, DIR_X=3, STEP_Y=4, DIR_Y=5, EN=6`) and laser (`Pin 11`).
2. Optionally run `firmware/hardware_test/hardware_test.ino` to verify motor direction and wiring.

### 2. Vision Host (Python)
```bash
pip install -r requirements.txt
python mergen.py           # YOLO mode (or SIM mode without Arduino)
python mergen_red_hud.py   # HSV red-contour mode
```

Press `T` or `Space` to cycle targets, `Q` to quit.

---

## License

GPLv3 — Semih Aydın
