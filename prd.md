# Shoe-Mounted Gait Analysis Wearable — Production Implementation Guide

**Scope:** ESP32 + MPU6050 (Tier 1) → bilateral BLE + asymmetry (Tier 2) → FSR ground-truth validation (Tier 3)
**Audience:** a single developer building this from zero, following the document top to bottom, making no undocumented architectural decisions.
**Status of source material:** this document supersedes the original build plan and folds in every fix from the technical audit and the noise-troubleshooting note. Where the audit's proposed fix was itself incomplete or wrong, that is called out explicitly below — don't cross-reference the original three documents, this one is self-contained and is the only one that should be followed.

---

## How to read this document

Chapters are in build order. Do not skip ahead — later chapters assume the validation checks in earlier chapters passed. Each chapter has: Objective → Design rationale → Step-by-step implementation → Common mistakes → Validation checks before proceeding. Tier 2 and Tier 3 chapters are clearly marked; stop after Chapter 6 if you only want Tier 1.

---

## Reconciliation Decision Log

This is the authoritative resolution of every contradiction, gap, or unverified claim found across the original plan, the audit, and the noise note. Every later chapter implements these decisions without re-litigating them. Where I could not verify something, that is stated instead of guessed.

| # | Issue | Resolution (binding) |
|---|---|---|
| D1 | Sensor-frame Z read as "vertical" | Never read raw sensor-frame accel for gait detection. Use the DMP's gravity-compensated **world-frame** linear acceleration (`dmpGetLinearAccelInWorld`) as the primary signal. This is orientation-invariant with respect to mounting angle and rotates correctly through the gait cycle. See Ch.2. |
| D2 | DMP vs. raw-register signal-path ambiguity | **One signal path, one FIFO read per loop iteration.** Quaternion, raw accel, and raw gyro are all extracted from the *same* 42-byte DMP FIFO packet via `dmpGetQuaternion()`, `dmpGetAccel()`, and `dmpGetGyro()` — confirmed present together in the library source. No separate/parallel raw register polling loop. This makes every derived value (linear accel, gyro-Z, gravity vector) sample-aligned by construction, which also resolves the original "DMP vs. raw filtering" contradiction. |
| D3 | Accel full-scale range / clipping | **Do not rely on `setFullScaleAccelRange()` to fix DMP-path clipping.** The DMP firmware's internal gravity-subtraction math (`dmpGetLinearAccel`) uses a *hardcoded* internal accel scale baked into the DMP firmware blob, independent of whatever FSR you set on the user-facing `ACCEL_CONFIG` register — the constant differs between library forks (some use a value consistent with ±2g, others with ±4g). Setting `MPU6050_ACCEL_FS_8` changes what raw *register* reads report, but does **not** change what the DMP's own FIFO-internal accel channel does. Practical implication: assume the DMP accel path clips somewhere in the 2–4g range regardless of your FSR setting, verify empirically in Ch.2, and read the two mitigation paths there before assuming this is fixed. |
| D4 | Sample rate asserted, not engineered | DMP FIFO packets arrive at a fixed rate set by the DMP's internal rate divisor (default ~100 Hz for the standard demo firmware), driven by hardware interrupt — not by `Serial.print` timing. Every sample gets a `micros()` timestamp at read time, from Week 1 onward, no exceptions. Actual achieved rate is measured and logged, never assumed. See Ch.2 §2.4. |
| D5 | Double low-pass filtering (DLPF + Butterworth) | Hardware DLPF is set to its highest-bandwidth *filtering* setting (`DLPF_CFG=2`, ≈94/98 Hz accel/gyro bandwidth) — anti-aliasing only, not shaping. All real shaping happens once, in software, in Python (Ch.4). This is offline and non-causal (`filtfilt`) by design — see D9. |
| D6 | Gyro bias — boot-only calibration | Boot-time zero (Ch.2) **and** periodic re-zero during detected stationary phases within a session (Ch.5), not boot-only. |
| D7 | Toe-off axis unverified ("pitch" assumed = Z) | An explicit axis-identification trial is mandatory before finalizing any threshold (Ch.5 §5.1). No axis is assumed from mounting orientation. |
| D8 | `find_peaks(height=...)` left as a placeholder | Threshold is *derived*, never hand-tuned: `height = mean + k·std` computed from a mandatory 60 s standing-still trial captured per unit, per session. See Ch.4 §4.4. |
| D9 | Real-time firmware port ("keep it simple OR port to firmware") | **Resolved: do not port the filter/peak-detection pipeline to firmware**, for Tier 1–3 as scoped in this document. `filtfilt` is zero-phase and non-causal — it needs the whole signal in memory and cannot run sample-by-sample on-device without redesign (causal IIR + accepted phase lag + causal peak detection without lookahead, which is materially harder and out of scope). All processing is offline, in Python, on a laptop/phone that receives streamed or logged data. This is stated once, here, and not revisited as an open question elsewhere in this document. |
| D10 | TP4056 → ESP32 "5V/VIN" power path, brownout risk | Power architecture must be identified **before** wiring, not discovered after intermittent resets. See Ch.6 §6.2 for the decision procedure and required verification test. |
| D11 | No power budget calculated; "30 min" vs. likely 3–5 h | A worked estimate is provided in Ch.6 §6.2, explicitly labeled as an estimate to be confirmed by measurement (in-line multimeter/USB power meter), not trusted as delivered fact. |
| D12 | BLE sync jitter vs. asymmetry metric magnitude | Central timestamps on receipt (not device clock). Connection interval is requested aggressively low from the ESP32 peripheral side, but the **achieved** interval is negotiated by whatever OS Bluetooth stack is acting as central and is not fully under firmware control — this must be logged and reported as a measured jitter bound alongside every asymmetry number, never presented as exact. See Ch.7 §7.3. |
| D13 | FSR ground-truth threshold undefined; nonlinearity unaddressed | Per-unit static loaded/unloaded calibration is mandatory before FSR data is used as ground truth, mirroring the standing-still derivation used for `find_peaks`. See Ch.8 §8.2. |
| D14 | Timeline contradiction (soldering "week 2" vs. "week 7–8") | Resolved in favor of early soldering. The master timeline in this document moves permanent mechanical connections to **Week 2**, immediately after confirming raw signal presence on breadboard. Ch.2/Ch.6 reflect this; there is no other timeline in this document to contradict it. |
| D15 | Unverifiable StrideLink first-prototype cost claim (~₹8,300) | **Dropped.** Not used anywhere in this document, including in the SSIP-presentation guidance in Ch.14. If you want a cost comparison for a submission, cite your own BOM total only, and do not claim a competitor's prototype cost without a source you can point to. |
| D16 | TP4056/battery reverse-polarity risk, non-standardized JST pinout | Binding safety step added to Ch.6 §6.1: verify battery `+` lead with a multimeter against the TP4056 `BAT+` pad **before** first connection, every time you receive a new battery or charger unit, even from the same supplier. |
| D17 | BOM prices/links | Treated as planning estimates only, not live quotes. Re-verify price and stock at checkout. Not re-stated with false precision anywhere else in this document. |

---

## Chapter 0 — Architecture & Repository Structure

### 0.1 Objective
Establish the system architecture and on-disk layout before any code is written, so later chapters have a fixed place to put every file and no chapter needs to invent structure mid-stream.

### 0.2 Design rationale
Three tiers share firmware and analysis code almost entirely; the differences are additive (BLE in Tier 2, FSR + SD in Tier 3). A shared-library layout avoids duplicating the MPU/DMP wrapper and calibration code three times, which was an implicit hidden dependency in the original plan (Tier 2/3 sections assumed Tier 1 firmware code would just be "reused" without saying how). This document makes that explicit via a shared Arduino library.

The system has exactly three roles, and every module you build belongs to exactly one:
- **Peripheral firmware** (ESP32, one per shoe): samples the DMP FIFO, computes calibration, transmits or logs.
- **Central** (Python, laptop or phone-adjacent laptop): Tier 1 = serial CSV logger. Tier 2+ = BLE central that connects to both peripherals, timestamps on receipt, writes raw CSVs.
- **Offline analysis** (Python, same or different machine, run after the fact): filtering, peak detection, phase segmentation, asymmetry, FSR validation, reporting. Never runs on the ESP32 (D9).

### 0.3 Repository layout

```
gait-wearable/
├── firmware/
│   ├── shared_lib/                  # Arduino library, used by all tiers
│   │   ├── GaitIMU.h / GaitIMU.cpp        # DMP init, FIFO read, one struct out
│   │   ├── GaitCalibration.h / .cpp       # boot-time + periodic gyro re-zero
│   │   └── GaitConfig.h                   # pins, constants, shared across tiers
│   ├── tier1_single_unit/
│   │   └── tier1_single_unit.ino
│   ├── tier2_ble_unit/
│   │   ├── tier2_ble_unit.ino
│   │   └── GaitBLE.h / .cpp
│   └── tier3_fsr_unit/
│       ├── tier3_fsr_unit.ino
│       └── GaitFSR.h / .cpp
├── central/
│   ├── serial_logger.py             # Tier 1
│   ├── ble_central.py               # Tier 2+
│   └── requirements.txt
├── analysis/
│   ├── ingest.py
│   ├── resample.py
│   ├── noise_floor.py
│   ├── filter.py
│   ├── peak_detect.py
│   ├── phase_segment.py
│   ├── asymmetry.py
│   ├── fsr_validate.py
│   ├── pipeline.py                  # orchestrates the above, CLI entry point
│   └── requirements.txt
├── data/
│   ├── raw/<unit_id>/<trial_name>.csv
│   ├── processed/
│   └── trial_manifest.csv           # one row per trial, ground-truth step count, condition
├── tests/
│   ├── test_resample.py
│   ├── test_peak_detect.py
│   ├── test_phase_segment.py
│   ├── test_asymmetry.py
│   └── test_fsr_calibration.py
├── docs/
│   ├── bom.md
│   ├── wiring/
│   └── validation_reports/
└── README.md
```

### 0.4 Data flow (end to end, Tier 3 — subset it for Tier 1/2)

```
[MPU6050] --I2C--> [ESP32 DMP FIFO packet: quaternion + raw accel + raw gyro, one read]
     |
     v
[GaitIMU: dmpGetQuaternion, dmpGetGravity, dmpGetAccel, dmpGetGyro, dmpGetLinearAccelInWorld]
     |                                                    [FSR ADC read, same loop iteration]
     v                                                              |
[timestamp = micros()] -----------------------------------------> [merge into one record]
     |
     v
Tier 1: Serial --> central/serial_logger.py --> data/raw/<unit>/<trial>.csv
Tier 2/3: BLE notify --> central/ble_central.py (receipt timestamp, both units) --> data/raw/

     |
     v  (offline, after capture)
analysis/pipeline.py:
  ingest -> resample to uniform grid -> noise-floor stats (standing trial)
  -> Butterworth filter -> derived-threshold find_peaks -> phase segmentation
  -> per-trial accuracy score -> (Tier 2) asymmetry -> (Tier 3) FSR cross-validation
     |
     v
data/processed/<trial>.parquet + docs/validation_reports/<trial>.md
```

### 0.5 Common mistakes
- Writing Tier 2 firmware as a copy-paste of Tier 1 instead of `#include`-ing `shared_lib` — you will fix a calibration bug in one and not the other.
- Putting analysis code on the ESP32 "to be safe later" — explicitly out of scope per D9; don't build for it.
- Skipping `data/trial_manifest.csv` and encoding ground truth only in filenames — filenames are for humans, the manifest is what `pipeline.py` actually reads (Ch.3).

### 0.6 Validation before proceeding
- [ ] Repository skeleton above exists on disk (empty files are fine at this point).
- [ ] You can state, in one sentence, which of the three roles (peripheral firmware / central / offline analysis) each file you're about to write belongs to.

---

## Chapter 1 — Environment & Project Setup

### 1.1 Objective
Get a reproducible toolchain in place once, so no later chapter has an implicit "and make sure your environment is set up for this" step.

### 1.2 Design rationale
Splitting environment setup out of the firmware chapter matters because Tier 1 already needs both an Arduino toolchain and a Python toolchain simultaneously (firmware + serial logger), and conflating "install the IDE" with "write the DMP init code" is how steps get skipped.

### 1.3 Step-by-step implementation

**Arduino / firmware side:**
1. Install Arduino IDE (2.x).
2. Boards Manager → search `esp32` → install Espressif's ESP32 board package. Select your exact board (generic "ESP32 Dev Module" is fine for the 38-pin WROOM-32 board in the BOM).
3. Library Manager → install `Adafruit BNO055` and `Adafruit Unified Sensor` **only if** you plan the Tier 2 BNO055 upgrade path (Ch.7). Not needed for MPU6050-only builds.
4. MPU6050 driver: clone `https://github.com/jrowberg/i2cdevlib` and copy `Arduino/MPU6050` and `Arduino/I2Cdev` into your Arduino `libraries/` folder (this library is not distributed via Library Manager). **Pin the exact commit/date you copied** in `docs/bom.md` — the DMP FIFO packet layout has changed between library versions (D2/D3), so "whatever i2cdevlib is on GitHub today" is not a safe long-term dependency to leave floating.
5. Copy `firmware/shared_lib/` into your Arduino `libraries/` folder as a symlink or copy (so `.ino` sketches can `#include <GaitIMU.h>`).

**Python / analysis side:**
```bash
python3 -m venv .venv
source .venv/bin/activate   # or .venv\Scripts\activate on Windows
pip install pandas numpy scipy matplotlib pyserial pytest
pip freeze > analysis/requirements.txt
```
Tier 2+ additionally needs a cross-platform BLE central library since the central role runs on a laptop, not an ESP32:
```bash
pip install bleak
pip freeze >> central/requirements.txt
```
`bleak` is used deliberately over writing an ESP32-as-central sketch — it removes an entire second firmware role from your project and lets your central logic live in the same Python environment as your analysis code.

### 1.4 Common mistakes
- Installing `Adafruit_MPU6050` (a different, non-DMP Adafruit library) instead of `jrowberg/i2cdevlib`. They are not interchangeable — the DMP fusion this whole plan depends on (D1, D2) only exists in i2cdevlib's `MPU6050_6Axis_MotionApps20`/`612` variant.
- Two people on the same team using different i2cdevlib checkout dates and getting different FIFO packet sizes. Pin the version (Step 4).

### 1.5 Validation before proceeding
- [ ] `File > Examples > MPU6050 > MPU6050_DMP6` appears in the Arduino IDE (confirms the library installed correctly, before you've wired anything).
- [ ] `python -c "import pandas, numpy, scipy, serial"` runs with no errors.
- [ ] (Tier 2+) `python -c "import bleak"` runs with no errors.

---

## Chapter 2 — Single-Sensor Firmware (Tier 1 core)

### 2.1 Objective
Get one MPU6050 + ESP32 producing a timestamped, gravity-compensated, world-frame acceleration + synchronized gyro stream over Serial — the one signal path decided in D1/D2, correctly configured per D3/D4, with permanent connections soldered per D14 before you spend a week debugging phantom noise.

### 2.2 Wiring (unchanged from original plan, confirmed correct)
MPU6050 → ESP32 (I2C):
- VCC → 3.3V, GND → GND, SCL → GPIO 22, SDA → GPIO 21

**Per D14: solder or hot-glue this connection now, on a small perfboard, before writing any code.** Do not prototype the DMP bring-up on a breadboard with jumper wires — mechanical noise from flexing jumpers is, per the noise analysis, the dominant noise source in weeks 1–4, and there is no reason to pay that cost when the wiring is only four wires and known correct in advance.

### 2.3 DMP bring-up — the one signal path (D1, D2)

Start from the standard `MPU6050_DMP6` example as a reference for the initialization sequence (interrupt pin, `dmpInitialize()`, `dmpGetFIFOPacketSize()`), but do not use its raw-Z-into-`find_peaks` approach. Your loop reads **one** FIFO packet per iteration and extracts everything from it:

```cpp
#include "GaitIMU.h"   // shared_lib wrapper — see below

GaitIMU imu;

void setup() {
  Serial.begin(115200);
  imu.begin();  // wraps dmpInitialize(), DLPF config (2.4), boot calibration (Ch.2.5)
}

void loop() {
  GaitSample s;
  if (imu.readNext(s)) {           // blocks until one full FIFO packet is available
    Serial.printf("%lu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
      s.timestamp_us,
      s.overflow_flag,
      s.linaccel_world.x, s.linaccel_world.y, s.linaccel_world.z,
      s.gyro.x, s.gyro.y, s.gyro.z);
  }
}
```

`GaitIMU::readNext()` internally does exactly this, all from the same packet (this is the D2 resolution — do not split this into two functions that read the FIFO twice):

```cpp
// GaitIMU.cpp (core of readNext)
bool GaitIMU::readNext(GaitSample &out) {
  if (!dmpReady) return false;

  uint16_t fifoCount = mpu.getFIFOCount();
  mpuIntStatus = mpu.getIntStatus();

  // FIFO overflow handling — same pattern as the reference DMP6 example (D2 note:
  // this is the one place we deliberately mirror the known-correct upstream flow)
  if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
    mpu.resetFIFO();
    out.overflow_flag = 1;
    return false;   // caller just skips this iteration; no data to report
  }
  if (!(mpuIntStatus & 0x02)) return false;   // no DMP packet ready yet

  while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
  mpu.getFIFOBytes(fifoBuffer, packetSize);
  fifoCount -= packetSize;

  out.timestamp_us = micros();               // D4: timestamp at the moment of read

  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetAccel(&aa, fifoBuffer);           // raw accel, SAME packet
  mpu.dmpGetGyro(&gy, fifoBuffer);            // raw gyro,  SAME packet — see note below
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetLinearAccel(&aaReal, &aa, &gravity);
  mpu.dmpGetLinearAccelInWorld(&aaWorld, &aaReal, &q);

  out.linaccel_world = { aaWorld.x, aaWorld.y, aaWorld.z };
  out.gyro           = { (float)(gy.x - gyroBiasX), (float)(gy.y - gyroBiasY), (float)(gy.z - gyroBiasZ) };
  out.overflow_flag  = 0;
  return true;
}
```

**Important version note (part of D2's resolution, don't skip):** `dmpGetGyro()` is present in the `MPU6050_6Axis_MotionApps20` source, extracting gyro from the same FIFO packet as the quaternion and accel — confirmed directly against the library source, not assumed. However, the exact byte offsets it reads differ between the `MotionApps20` and `MotionApps612` variants of this library, which is exactly why you pinned a specific version in Ch.1.3 Step 4 — **do not** mix a `.h` from one variant with a `.cpp` from another, and if `dmpGetGyro` is missing from your specific checkout, that means you have a variant that doesn't expose it, not that the function doesn't exist in general — check your installed header before assuming you need a workaround.

### 2.4 Hardware filter + sample rate (D4, D5)

In `GaitIMU::begin()`:
```cpp
mpu.setDLPFMode(2);   // DLPF_CFG = 2, ≈94 Hz accel / 98 Hz gyro bandwidth — anti-aliasing only.
                       // Do NOT set this lower (e.g. the 20–40 Hz range suggested for "denoising"
                       // in the original notes) — real shaping happens once, in software (Ch.4, D5).
```
The DMP FIFO packet rate is fixed by the DMP's internal firmware rate divisor, not by your loop speed — but you still must **measure**, not assume, your effective rate:
- Every logged row includes `timestamp_us` (already in the schema above).
- After your first 60-second capture (Ch.3), compute `1e6 / mean(diff(timestamp_us))` in Python and record it in the trial manifest. If it isn't within ~5% of the nominal DMP output rate for your firmware build, resample before filtering (Ch.4 §4.2) rather than assuming 100 Hz.

### 2.5 Boot-time gyro calibration + accel-clipping check (D3, D6)

```cpp
// GaitCalibration.cpp — called once from GaitIMU::begin(), foot must be stationary
void GaitCalibration::calibrateGyroBoot(MPU6050 &mpu, int32_t &biasX, int32_t &biasY, int32_t &biasZ) {
  long sumX = 0, sumY = 0, sumZ = 0;
  const int N = 200;
  for (int i = 0; i < N; i++) {
    sumX += mpu.getRotationX();
    sumY += mpu.getRotationY();
    sumZ += mpu.getRotationZ();
    delay(5);
  }
  biasX = sumX / N; biasY = sumY / N; biasZ = sumZ / N;
}
```
This uses direct register reads (not the FIFO) deliberately — it runs once, before the DMP FIFO loop starts, specifically to get a clean stationary baseline without interrupt-driven packet timing complicating a one-shot averaging loop. This does not violate D2 (which governs the *running* signal path, not a one-time pre-loop calibration step).

**Clipping check (D3) — run this in Week 1, not later:** after your first walking trial, plot `linaccel_world` magnitude in Python. If heel-strike peaks are flat-topped at a suspiciously round, repeating maximum value rather than sharp, that is DMP-internal clipping, and `setFullScaleAccelRange()` will **not** fix it (D3). Your two options, in order of effort:
1. **Accept it for walking-pace gait** (most likely to be sufficient — dynamic linear acceleration after gravity subtraction is often within the DMP's internal ceiling for normal walking, even if raw pre-subtraction values are close to it). Confirm by checking whether the clipped fraction of your heel-strike peaks is a small minority of trials across slow/normal/fast conditions.
2. **Abandon the DMP path** for the accel channel specifically and compute your own gravity removal from raw `getAcceleration*()` reads at a manually set `MPU6050_ACCEL_FS_8`, using the DMP quaternion only for the rotation needed to remove gravity. This is materially more code (you lose the free fusion) and should only be done if step 1's check actually fails on your hardware — don't do this preemptively.

### 2.6 Common mistakes
- Calling `setFullScaleAccelRange(MPU6050_ACCEL_FS_8)` and believing this fixed clipping in `linaccel_world` — it changes raw register reads only (D3). Verify with the plot in §2.5, don't assume.
- Reading gyro via a second, separate `getRotationZ()` call elsewhere in the loop "for convenience" — this reintroduces the exact signal-path ambiguity D2 exists to eliminate. If `dmpGetGyro()` isn't available in your checkout, fix that at the library level (Ch.1), don't patch around it with a second read source silently.
- Forgetting the `mpuIntStatus & 0x10` overflow check and being confused by garbage data after a few minutes of runtime — this is the single most common i2cdevlib DMP failure mode and it fails silently if unchecked.

### 2.7 Validation before proceeding
- [ ] Serial output shows six comma-separated floats + timestamp + overflow flag, updating at a visually steady rate.
- [ ] Standing still for 10 s produces `linaccel_world` magnitude close to zero (gravity correctly subtracted) and low-variance gyro values (bias correctly zeroed).
- [ ] Walking 20 steps produces visible, non-flat-topped peaks in `linaccel_world` magnitude when plotted.
- [ ] Measured sample rate (§2.4) is recorded, not assumed.
- [ ] MPU6050 is soldered/hot-glued to a perfboard with the ESP32, not on an open breadboard (D14).

---

## Chapter 3 — Data Capture Protocol & Structured Dataset

### 3.1 Objective
Replace "walk around and dump Serial to a CSV" with a structured, repeatable trial protocol that later chapters can rely on programmatically — this is what makes the derived-threshold approach (D8) and accuracy scoring (Ch.4 §4.5) possible at all.

### 3.2 Design rationale
Every threshold and validation check in this document (noise floor, `find_peaks` height/prominence, gyro re-zero windows, FSR calibration) depends on having specific, labeled trial types on disk — not one long unstructured walk. This chapter exists so Ch.4/5/8 can say "load the standing-still trial" and mean something concrete.

### 3.3 Central-side logger (Tier 1)

```python
# central/serial_logger.py
import serial, csv, sys, time

def log_trial(port: str, baud: int, out_path: str, duration_s: float):
    ser = serial.Serial(port, baud, timeout=1)
    with open(out_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp_us", "overflow", "ax", "ay", "az", "gx", "gy", "gz"])
        t_end = time.time() + duration_s
        while time.time() < t_end:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue
            fields = line.split(",")
            if len(fields) == 8:
                writer.writerow(fields)
    ser.close()

if __name__ == "__main__":
    port, out_path, duration_s = sys.argv[1], sys.argv[2], float(sys.argv[3])
    log_trial(port, 115200, out_path, duration_s)
```

### 3.4 Required trial set (run in this order, every session)

| Trial type | Duration | Condition | Why (ties to later chapter) |
|---|---|---|---|
| Standing still | 60 s | Immediately after boot, foot flat and stationary | Noise floor for `find_peaks` threshold (Ch.4 §4.4) and re-zero baseline (Ch.5 §5.2) |
| Axis-ID | ~10 s | Foot flat, then rotate toe upward in a single deliberate motion, hold, return | Confirms which raw gyro channel is anatomical pitch (Ch.5 §5.1) — mandatory per D7, not assumed from mounting |
| Slow walk | 20 known steps | Repeat ×3 | Step-count sanity check (Ch.4 §4.5); slow-pace threshold generalization |
| Normal walk | 20 known steps | Repeat ×3 | Primary tuning condition |
| Fast walk | 20 known steps | Repeat ×3 | Fast-pace threshold generalization |
| (Optional) Turning / stairs | ~20 s each | | Stress-tests peak detector against non-straight-line gait — not used for threshold derivation, only for robustness testing (Ch.11) |

Each trial is its own CSV file, named `<condition>_<n>steps_trial<k>.csv` (e.g. `normal_20steps_trial2.csv`), saved under `data/raw/<unit_id>/`.

### 3.5 Trial manifest (mandatory, not optional — see Ch.0 §0.6)

```
# data/trial_manifest.csv
trial_file,unit_id,condition,known_step_count,date,notes
data/raw/left/standing_trial1.csv,left,standing,0,2026-07-10,boot calibration baseline
data/raw/left/normal_20steps_trial1.csv,left,normal,20,2026-07-10,
data/raw/left/fast_20steps_trial2.csv,left,fast,20,2026-07-10,
```
`analysis/pipeline.py` reads this file to know ground truth per trial — it never parses step counts out of filenames with string splitting, which is fragile and was an implicit, undocumented assumption in the original plan's "walk 20 steps, check the count" instruction.

### 3.6 Common mistakes
- Running the standing-still trial *after* a walking trial instead of immediately after boot — thermal drift (D6) means a stale baseline understates real bias.
- Skipping the axis-ID trial because "the sensor is obviously mounted flat" — mounting orientation on a shoelace/tongue is not guaranteed reproducible session to session; the whole point of D7 is not to assume this.
- Treating the manifest as documentation instead of a file the pipeline actually reads — it must stay in sync with `data/raw/`, or `pipeline.py` will fail loudly (Ch.9), which is the intended behavior, not a bug to suppress.

### 3.7 Validation before proceeding
- [ ] `data/raw/<unit_id>/` contains one file per row in §3.4's table.
- [ ] `data/trial_manifest.csv` has one row per file, ground truth counts filled in by hand from the physical walk (not inferred).
- [ ] Standing-still CSV's `overflow` column is all zeros — if not, fix Ch.2 before proceeding, don't tune around it.

---

## Chapter 4 — Offline Signal Processing Pipeline

### 4.1 Objective
Turn a raw per-trial CSV into a step count and confirm it against ground truth, with every threshold in the pipeline derived from data rather than hand-tuned (D8), and correct handling of the sample-rate uncertainty from D4.

### 4.2 Ingestion + resampling to a uniform grid (D4)

```python
# analysis/ingest.py
import pandas as pd

def load_trial(path: str) -> pd.DataFrame:
    df = pd.read_csv(path)
    df = df[df["overflow"] == 0].reset_index(drop=True)   # drop overflow rows outright
    df["t_s"] = (df["timestamp_us"] - df["timestamp_us"].iloc[0]) / 1e6
    return df

def measured_rate_hz(df: pd.DataFrame) -> float:
    dt = df["t_s"].diff().dropna()
    return 1.0 / dt.mean()
```

```python
# analysis/resample.py
import numpy as np
from scipy.interpolate import interp1d

def resample_uniform(df, target_hz: float):
    """Resample onto a uniform time grid. Always run this — do not assume the
    DMP FIFO packet arrival was perfectly periodic (D4); this makes that
    assumption explicit and corrected rather than silently baked into the
    filter design."""
    t_uniform = np.arange(df["t_s"].iloc[0], df["t_s"].iloc[-1], 1.0 / target_hz)
    out = {"t_s": t_uniform}
    for col in ["ax", "ay", "az", "gx", "gy", "gz"]:
        f = interp1d(df["t_s"], df[col], kind="linear", bounds_error=False, fill_value="extrapolate")
        out[col] = f(t_uniform)
    import pandas as pd
    return pd.DataFrame(out)
```
`target_hz` is the *measured* rate from `measured_rate_hz()` on your standing-still trial (§3.4), rounded to the nearest 5 Hz — not hardcoded to 100.

### 4.3 Noise-floor statistics from the standing-still trial

```python
# analysis/noise_floor.py
import numpy as np

def noise_floor_stats(standing_df):
    """Returns per-axis mean/std used to derive both the find_peaks threshold (D8)
    and a sanity bound for the gyro re-zero step (Ch.5)."""
    accel_mag = np.sqrt(standing_df["ax"]**2 + standing_df["ay"]**2 + standing_df["az"]**2)
    return {
        "accel_mag_mean": accel_mag.mean(),
        "accel_mag_std": accel_mag.std(),
        "gyro_std": {axis: standing_df[axis].std() for axis in ["gx", "gy", "gz"]},
    }
```

### 4.4 Filtering + derived-threshold peak detection (D5, D8)

```python
# analysis/filter.py
from scipy.signal import butter, filtfilt

def lowpass(signal, fs_hz, cutoff_hz=20, order=4):
    """Single software shaping stage (D5). filtfilt is zero-phase and non-causal —
    this is an offline pipeline by design (D9), so that's fine here. Do not port
    this function to firmware without redesigning it as a causal filter first."""
    b, a = butter(order, cutoff_hz, btype="low", fs=fs_hz)
    return filtfilt(b, a, signal)
```

```python
# analysis/peak_detect.py
import numpy as np
from scipy.signal import find_peaks

def detect_steps(accel_mag_filtered, fs_hz, noise_std, k=4, min_step_interval_s=0.4):
    """Threshold is derived from the standing-still noise floor (D8), not hand-tuned.
    k=4 is a starting point — see Ch.11 for how to validate/adjust it against the
    slow/normal/fast trial set, not against a single walk."""
    height = k * noise_std
    distance = int(min_step_interval_s * fs_hz)
    peaks, props = find_peaks(accel_mag_filtered, height=height, distance=distance, prominence=height * 0.5)
    return peaks, props
```

### 4.5 Accuracy scoring against the manifest

```python
# analysis/pipeline.py (excerpt — step-count scoring stage)
def score_trial(detected_count: int, known_count: int) -> dict:
    error = detected_count - known_count
    return {
        "detected": detected_count,
        "known": known_count,
        "error": error,
        "error_pct": (error / known_count * 100) if known_count else None,
    }
```
Run this for every slow/normal/fast trial in the manifest, not just one. If accuracy diverges by walking speed, that is a real finding to report (Ch.13), not a bug to hide by re-tuning `k` until one trial passes.

### 4.6 Common mistakes
- Hardcoding `fs=100` in the Butterworth design instead of passing the measured/resampled rate — this was the original plan's exact bug (D4); don't reintroduce it here by copy-pasting an old snippet.
- Using `height=...` as a magic number tuned on one trial and never revisited — see D8; the threshold must be recomputed per unit, per session, from that session's own standing-still trial, because gyro/accel bias and noise floor are unit- and session-specific.
- Scoring only the "normal" pace trial and reporting that number as overall accuracy — report per-condition accuracy (§4.5), the original plan's single "walk 20 steps" check is a sanity check, not a validation methodology.

### 4.7 Validation before proceeding
- [ ] `measured_rate_hz()` on your standing trial is within ~5% of what you resample to.
- [ ] Detected step count is within ±1 of known count on at least 2 of 3 repeats for slow, normal, **and** fast conditions separately.
- [ ] You can show a before/after plot of one heel-strike transient through the Butterworth filter and confirm the rise time hasn't been smeared into a rounded bump (D5's stated risk, checked, not assumed away).

---

## Chapter 5 — Gait Phase Segmentation (Stance vs. Swing)

### 5.1 Objective
Detect toe-off from the gyro channel on a *verified* anatomical axis (D7), and compute stance/swing timing without gyro bias drifting the estimate over a multi-minute trial (D6).

### 5.2 Axis identification (mandatory, D7)

Using the axis-ID trial captured in Ch.3 §3.4: load the CSV, plot `gx`, `gy`, `gz` over the ~10 s window, and find which channel shows a single sharp, large-amplitude excursion coinciding with the toe-up rotation you performed on camera/by hand-timing. That channel — whichever raw axis label it turns out to be — is your `toe_off_axis` for this physical mounting. Record it in `docs/bom.md` or a per-unit config comment; do not hardcode `gz` from the outset.

```python
# analysis/phase_segment.py (excerpt)
def identify_toe_off_axis(axis_id_df):
    """Run once per physical mount, not assumed. Returns 'gx' | 'gy' | 'gz'."""
    candidates = ["gx", "gy", "gz"]
    amplitudes = {c: axis_id_df[c].abs().max() for c in candidates}
    return max(amplitudes, key=amplitudes.get)
```

### 5.3 Periodic gyro re-zero during a session (D6)

Boot-time calibration (Ch.2 §2.5) is not sufficient for the 30-minute untethered trials targeted in Ch.6. Detect stationary double-support windows during a walking trial (low accel-magnitude variance over a short rolling window) and re-zero gyro bias against those windows rather than only at boot:

```python
def rolling_rezero(gyro_series, accel_mag_series, fs_hz, window_s=0.5, still_std_threshold=None):
    """still_std_threshold should come from noise_floor_stats() on the standing trial
    (Ch.4 §4.3), not a hand-picked constant — same D8 principle applied here."""
    win = int(window_s * fs_hz)
    rolling_std = accel_mag_series.rolling(win).std()
    stationary_mask = rolling_std < still_std_threshold
    if stationary_mask.sum() == 0:
        return gyro_series  # no stationary window found this trial — leave as-is, log a warning
    bias_estimate = gyro_series[stationary_mask].mean()
    return gyro_series - bias_estimate
```
This runs as a rolling correction across a long trial, not a single global subtraction — bias drifts with die temperature over the session (D6), so a single correction applied once mid-trial is an improvement over boot-only but still imperfect; treat this as reducing drift, not eliminating it, and don't claim more precision than that in Ch.13's validation report.

### 5.4 Stance/swing computation

```python
def segment_gait_cycle(heel_strike_idx, toe_off_idx, t_s):
    """heel_strike_idx from Ch.4's detect_steps(); toe_off_idx from a sharp
    angular-velocity-spike detector on the identified axis (§5.2), same
    derived-threshold principle as D8."""
    cycles = []
    for hs, to in zip(heel_strike_idx, toe_off_idx):
        if to <= hs:
            continue  # malformed pairing — see Ch.8 edge-case handling
        stance_time = t_s[to] - t_s[hs]
        cycles.append({"heel_strike_t": t_s[hs], "toe_off_t": t_s[to], "stance_time_s": stance_time})
    return cycles
```

### 5.5 Common mistakes
- Assuming "gyroscope pitch axis" means `gz` because that's what the original plan's calibration snippet defaulted to — that snippet's own comment says "or whichever axis you use for toe-off," which is precisely the ambiguity §5.2 exists to close. Don't carry the assumption forward.
- Re-zeroing gyro bias using a *global* mean over the whole trial instead of only stationary windows — this silently removes real signal during active walking, not just bias.
- Pairing heel-strike and toe-off events by array index instead of by time proximity — a missed or extra peak in either detector desynchronizes the pairing silently. Always pair by nearest-in-time with a sanity bound (e.g. reject pairs more than ~1 s apart), and log rejected pairs rather than dropping them silently (ties to Ch.9).

### 5.6 Validation before proceeding
- [ ] `identify_toe_off_axis()` output is recorded per unit, and matches what you observed by eye in the plot (sanity check the automation against the manual read).
- [ ] Stance time values across a normal-pace trial fall in a physiologically plausible range (roughly 0.5–0.8 s for adult normal-pace walking) — if you're getting 50 ms or 5 s stance times, that's a pairing bug (§5.5), not real gait data.
- [ ] Re-zero function finds at least one stationary window in a ≥30 s trial; if it never does, your `still_std_threshold` is miscalibrated against real walking noise — revisit §4.3, don't lower the threshold arbitrarily until it "works."

---

## Chapter 6 — Mechanical & Electrical Integration

### 6.1 Objective
Move off the breadboard permanently, wire power safely, and hit a genuinely verified (not asserted) runtime target.

### 6.2 Power architecture — resolve before wiring (D10)

The TP4056's `OUT+`/`OUT-` pins carry raw, unregulated LiPo voltage (3.0–4.2V across a discharge cycle). Before connecting anything:

1. **Identify your specific ESP32 board's power input architecture.** Two cases:
   - **Board has native LiPo support** (a JST connector + onboard charge/boost circuitry, common on "Feather"-style or explicitly "LiPo-ready" ESP32 boards) — connect the battery directly to the board's own JST input and skip the external TP4056 entirely for that board. Simpler and avoids the mismatch below.
   - **Bare generic ESP32 dev board** (as specified in the Tier 1 BOM) — its `5V` pin typically feeds an onboard AMS1117-class linear regulator whose input is expected to be a real ~5V USB rail. Feeding it 3.0–4.2V from a bare TP4056 output can leave the regulator under-driven, especially under a BLE TX current spike (Tier 2+).
2. **If you're in the second case (bare dev board + external TP4056):** check that board's regulator's documented minimum input voltage against your battery's discharge curve (down to ~3.0V at low charge) before relying on this path for anything beyond short bench tests. If the regulator's minimum input is above what your battery delivers late in a discharge cycle, either source a board with native LiPo support, or add a small boost converter between the TP4056 output and the ESP32's 5V input — do not simply wire it and hope, per D10.
3. **During your first 30-minute endurance trial (§6.4), watch Serial output for unexplained reboots** (`Serial.println` markers resetting, or ESP32's own boot-message reappearing mid-log). This is the signature of brownout under a BLE TX burst, not "noisy data" — treat it as a power-architecture bug, not a filtering problem.

### 6.3 Battery/charger safety (D16)

Most TP4056 modules do not have reverse-polarity protection despite carrying a protection IC for other functions, and JST connector polarity is not universally standardized across manufacturers. Before the first time you connect a battery to a TP4056 (and again for any new battery/charger pairing, even from the same supplier):
- Use a multimeter in DC voltage mode on the battery's bare JST pins to identify which is `+`.
- Confirm this matches the TP4056's silkscreened `BAT+` pad before plugging in.
- Do this every time you introduce a new battery or charger unit — don't rely on "it worked last time with a different unit."

### 6.4 Power budget — estimate, then measure (D11)

Rough estimate, explicitly not to be trusted without measurement: ESP32 active BLE draw is commonly cited in the tens-to-low-hundreds of mA range depending on TX activity, MPU6050 active current is a few mA, and a 500 mAh cell against a blended average in that range suggests something in the range of a few hours rather than the 30-minute floor stated in the original plan. **Do not report a runtime number in any validation document (Ch.13) that you have not measured.** Measure with either:
- An inline USB power meter between charger and TP4056 during a bench test with the load connected, or
- A multimeter in series on the battery lead during an actual walking trial (less convenient but accounts for real BLE duty cycling, not just idle draw).

### 6.5 Mounting

Hot glue or Velcro to shoelace/tongue, as in the original plan — no changes needed here, this part was never in dispute. Route wiring so it doesn't flex at the solder joints during ankle flexion; strain-relieve with a small dab of hot glue at the connector, not just at the sensor body.

### 6.6 Common mistakes
- Wiring TP4056 `OUT+` straight to a bare dev board's `5V` pin without checking that board's regulator spec, then spending days chasing "sensor noise" that is actually a brownout reset (D10).
- Trusting the battery JST's colored wire convention from one supplier and assuming it holds for a separately purchased charger module (D16).
- Reporting "runs for 30+ minutes" in a submission because the original plan said so, without ever running a real timed trial (D11).

### 6.7 Validation before proceeding
- [ ] Power architecture case (native LiPo board vs. bare dev board + TP4056) identified and documented in `docs/bom.md`.
- [ ] Battery polarity verified with a multimeter before first connection.
- [ ] A real, timed, untethered walking trial has been run and its actual duration recorded — not assumed from the datasheet math in §6.4.
- [ ] No unexplained resets appear in Serial/BLE logs during that trial.

---

## Chapter 7 — Tier 2: Bilateral System (BLE + Asymmetry)

*Everything in this chapter assumes Chapters 2–6 are validated on a single unit before you build a second one — don't parallelize this.*

### 7.1 Objective
Build an identical second peripheral, connect both to one Python central, timestamp on receipt (not device clock), and compute left-right stance-time asymmetry with an honestly reported jitter bound (D12).

### 7.2 Second unit

Build using the exact same `shared_lib` firmware, the exact same soldered-perfboard construction from Ch.6, and run through Ch.2's full validation checklist independently for this unit — including its own axis-ID trial (Ch.5 §5.1) and its own noise-floor/threshold derivation (Ch.4 §4.4). Do not assume the left unit's derived threshold applies to the right unit; MEMS unit-to-unit variation is exactly why D8 derives thresholds per unit in the first place.

### 7.3 BLE architecture and the honest limits of synchronization (D12)

**Peripheral side (ESP32, both units):** use the ESP32 Arduino core's `BLEDevice`/`BLEServer` API to advertise a GATT characteristic that notifies one `GaitSample` struct per DMP packet (same struct as the Serial schema in Ch.2, packed into bytes rather than CSV text for BLE — text parsing over BLE notify is wasteful and adds latency).

**Central side (Python, laptop):** use `bleak` to connect to both peripherals concurrently and timestamp **on receipt**, using the central's own clock — never the ESP32's `micros()` for cross-unit comparison, since the two boards' clocks are free-running and will drift relative to each other over a session.

```python
# central/ble_central.py (structure, not exhaustive)
import asyncio, time
from bleak import BleakClient

async def stream_unit(address: str, char_uuid: str, out_rows: list, unit_id: str):
    def handle_notify(_, data: bytearray):
        out_rows.append({
            "recv_time_s": time.monotonic(),   # central clock, not device clock — D12
            "unit_id": unit_id,
            "raw": bytes(data),
        })
    async with BleakClient(address) as client:
        await client.start_notify(char_uuid, handle_notify)
        await asyncio.sleep(TRIAL_DURATION_S)
        await client.stop_notify(char_uuid)
```

**On connection interval — set expectations correctly, don't oversell precision:**
The BLE specification's floor for connection interval is 7.5 ms (6 × 1.25 ms units). You can request an aggressive low interval from the firmware side (via the ESP-IDF GAP preferred-connection-parameters call, or through `NimBLE-Arduino` if you switch to it for finer control than the stock `BLEDevice` library exposes), but **the interval actually used is negotiated by whatever Bluetooth stack is acting as central** — a laptop's OS Bluetooth stack frequently will not honor an aggressive request and may enforce its own higher floor in practice. This is not fully under your firmware's control, and the original plan's framing of "set it to 7.5ms" as something you can simply configure and trust is incomplete.

**What to actually do:**
1. Request the low interval from firmware (document the exact call you used and its arguments in `docs/bom.md`, since the appropriate API differs depending on whether you're using the stock Arduino `BLEDevice` library or `NimBLE-Arduino`).
2. **Measure the achieved interval empirically** — log `recv_time_s` deltas for a single unit's notifications over a trial and compute the actual observed jitter distribution, rather than assuming the requested value took effect.
3. Report this measured jitter bound alongside every asymmetry number in Ch.13's validation report — e.g. "asymmetry = 4.2% ± estimated sync jitter of X ms based on measured inter-packet timing," not a bare percentage.

### 7.4 Asymmetry computation

```python
# analysis/asymmetry.py
def stance_asymmetry(left_stance_times, right_stance_times):
    import numpy as np
    l, r = np.mean(left_stance_times), np.mean(right_stance_times)
    avg = (l + r) / 2
    return (l - r) / avg * 100  # percent
```
Pair left/right stride cycles by nearest-in-time (same principle as Ch.5 §5.4's heel-strike/toe-off pairing), not by array index, since the two units are independently sampled and independently peak-detected.

### 7.5 Common mistakes
- Timestamping BLE packets with the ESP32's own `micros()` and comparing across units directly — this is exactly the "two separate boards' clocks drift" problem D12 exists to avoid; always use the central's receipt timestamp for cross-unit comparisons.
- Presenting a single asymmetry percentage without a jitter bound, when that jitter may be the same order of magnitude as the asymmetry itself (D12) — this is a credibility problem in any SSIP-style write-up, not just a technical nicety.
- Reusing the left unit's `find_peaks` threshold on the right unit's data "since they're the same hardware" — see §7.2.

### 7.6 Validation before proceeding
- [ ] Both units independently pass every Ch.2–6 validation checklist.
- [ ] Central receives notifications from both units concurrently in one trial without one unit's connection dropping the other's (test this explicitly, don't assume `bleak` handles it for free — see Ch.9 for reconnection handling).
- [ ] Measured connection-interval jitter is computed and recorded, not assumed to equal the requested value.
- [ ] Asymmetry is reported with its jitter bound in at least one real trial before this chapter is considered done.

---

## Chapter 8 — Tier 3: Ground-Truth Validation Layer (FSR)

### 8.1 Objective
Add an independent, non-IMU ground-truth signal (force sensors) to measure your IMU-based heel-strike detector's real accuracy in milliseconds, with a properly calibrated contact threshold (D13) instead of an assumed ADC cutoff.

### 8.2 Wiring + per-unit calibration (D13)

Wiring is a standard voltage divider, unchanged from the original plan:
- FSR leg 1 → 3.3V
- FSR leg 2 → both a 10kΩ resistor to GND *and* an ESP32 ADC pin (e.g. GPIO 34)

FSR402 sensors are nonlinear and vary unit to unit. The "foot down" vs. "foot up" ADC threshold is **not** a fixed number you can hardcode from a datasheet — calibrate it explicitly, per sensor, the same way you derived the `find_peaks` threshold from a standing trial (D8/D13):

```python
# analysis/fsr_validate.py
def calibrate_fsr_threshold(unloaded_adc_samples, loaded_adc_samples):
    """unloaded = sensor exposed, zero weight on it; loaded = full body weight
    statically applied. Run this once per sensor, not assumed to transfer
    across units or even across shoes for the same unit."""
    unloaded_mean = sum(unloaded_adc_samples) / len(unloaded_adc_samples)
    loaded_mean = sum(loaded_adc_samples) / len(loaded_adc_samples)
    return (unloaded_mean + loaded_mean) / 2   # midpoint threshold
```
Capture both `unloaded_adc_samples` and `loaded_adc_samples` as their own short trials (a few seconds each, foot fully off vs. fully weighted and still), added to `data/trial_manifest.csv` alongside the walking trials from Ch.3.

### 8.3 FSR-vs-IMU comparison

```python
def compare_fsr_to_imu(fsr_contact_times, imu_heel_strike_times, tolerance_s=0.05):
    """Pairs each IMU-detected heel strike with the nearest FSR ground-contact
    event within tolerance_s; unmatched events on either side are reported, not
    silently dropped — an unmatched IMU peak is a false positive, an unmatched
    FSR contact is a missed detection, and both numbers matter for Ch.13."""
    import numpy as np
    matched, false_positives, missed = [], [], list(fsr_contact_times)
    for t_imu in imu_heel_strike_times:
        diffs = [abs(t_imu - t_fsr) for t_fsr in missed]
        if diffs and min(diffs) <= tolerance_s:
            idx = int(np.argmin(diffs))
            matched.append({"imu_t": t_imu, "fsr_t": missed[idx], "error_s": t_imu - missed[idx]})
            missed.pop(idx)
        else:
            false_positives.append(t_imu)
    return {"matched": matched, "false_positives": false_positives, "missed_detections": missed}
```

### 8.4 Additional Tier 3 hardware (unchanged from original plan)
- MicroSD module (SPI) for offline logging when out of BLE range.
- Small vibration motor for haptic asymmetry feedback — trigger this from the central (Python), not firmware, in this document's scope: the central already computes asymmetry (Ch.7 §7.4); sending a short command back to the peripheral over BLE to fire the motor is a small, well-scoped addition. Do not compute asymmetry redundantly on-device — this would violate D9's decision to keep processing off the ESP32.

### 8.5 Common mistakes
- Assuming a single "foot down" ADC threshold works across both feet's FSR sensors — calibrate each independently (§8.2).
- Reporting FSR-vs-IMU error without separating false positives from missed detections — a single "average error" number hides whether your algorithm's failure mode is over-counting or under-counting.
- Building the haptic feedback loop as a second, independent asymmetry computation on-device "for responsiveness" — this creates two sources of truth for the same metric; keep it single-sourced from the central per D9.

### 8.6 Validation before proceeding
- [ ] Each FSR sensor has its own calibrated threshold from a real loaded/unloaded trial, recorded in the manifest.
- [ ] `compare_fsr_to_imu` has been run on at least one normal-pace trial, and the matched-pair error distribution (in ms) is recorded — this is your real, reportable accuracy number for Ch.13, not the earlier slow-motion-video estimate alone.
- [ ] False positives and missed detections are reported as separate counts, not merged into one error metric.

---

## Chapter 9 — Firmware & Pipeline Robustness (Error Handling and Recovery)

### 9.1 Objective
Enumerate the specific failure modes this system will actually hit — most already identified implicitly in earlier chapters — and give each one an explicit, non-silent handling path, so failures show up as visible signals rather than corrupted-looking data.

### 9.2 Firmware-side failures

| Failure | Detection | Recovery |
|---|---|---|
| DMP FIFO overflow | `mpuIntStatus & 0x10`, or `fifoCount == 1024` (Ch.2 §2.3) | `mpu.resetFIFO()`, mark `overflow_flag=1` for that iteration, continue — never silently drop without marking it, since a run of overflow flags is itself diagnostic (usually means your loop is doing too much work between FIFO reads, e.g. blocking BLE calls — see §10) |
| I2C bus glitch / MPU6050 not acknowledging | `dmpInitialize()` return code ≠ 0 at boot, or repeated `getIntStatus()` failures at runtime | At boot: halt and blink an onboard LED error pattern rather than proceeding into `loop()` with a non-functional sensor (silent garbage data is worse than an obvious hang). At runtime: if I2C reads start failing after having worked, this is very likely the mechanical/soldering issue Ch.6 exists to prevent — don't add software retry logic as a substitute for a solid physical connection. |
| BLE disconnect mid-trial (Tier 2+) | `bleak` connection-lost callback / exception on `start_notify` | Central attempts one reconnect with a short backoff (e.g. 2s), logs the gap explicitly in the output CSV as a marked discontinuity (a row noting `disconnect_start`/`disconnect_end` timestamps) rather than silently splicing data across the gap as if it were continuous — Ch.5's stance/swing pairing must never pair a heel-strike before a gap with a toe-off after it. |
| Brownout reset under BLE TX burst | Serial/BLE stream shows the ESP32 boot banner reappearing mid-trial (Ch.6 §6.2) | This is a power-architecture bug (D10), not a software one — do not add a watchdog-triggered "auto-resume" as a workaround; fix the regulator input per Ch.6 before continuing to Tier 2+ trials. |
| Low battery mid-trial | Not explicitly instrumented in this document's scope — **stated as a known gap**, not guessed at: if you want low-battery detection, it requires either a fuel-gauge IC (not in the BOM) or ADC-sampling the raw battery voltage through a divider, which interacts with the power architecture decision in Ch.6 §6.2 and should be designed alongside it, not bolted on afterward. |

### 9.3 Pipeline-side failures

| Failure | Detection | Recovery |
|---|---|---|
| Manifest/file mismatch (Ch.3 §3.7) | `pipeline.py` checks every manifest row's `trial_file` exists on disk before processing anything | Fail loudly with a clear message naming the missing file — do not skip silently and produce a report with fewer trials than expected. |
| No stationary window found for gyro re-zero (Ch.5 §5.3) | `rolling_rezero()` returns unmodified series | Log a warning per trial; do not treat this trial's stance-time output as equally trustworthy as one where re-zero succeeded — flag it in the validation report (Ch.13). |
| Heel-strike/toe-off pairing failure (Ch.5 §5.5, Ch.8 §8.3) | Unpaired peaks beyond the tolerance window | Report unpaired events explicitly as counts, never drop them without a trace in the output. |
| Resampling extrapolation at trial edges (Ch.4 §4.2) | `interp1d(..., fill_value="extrapolate")` | Trim the first/last ~0.1s of any resampled trial before peak detection — extrapolated edge samples are not real sensor data and can produce spurious edge peaks. |

### 9.4 Common mistakes
- Adding retry/backoff logic to mask a mechanical or power problem instead of fixing the physical issue (I2C retries for a bad solder joint, watchdog resets for a brownout).
- Silently interpolating across a BLE disconnect gap as if it were continuous data — this corrupts exactly the stance-time and asymmetry numbers the whole Tier 2 build exists to produce.
- Treating "the pipeline ran without crashing" as equivalent to "the pipeline produced trustworthy output" — the tables above exist specifically because those are different claims.

### 9.5 Validation before proceeding
- [ ] Deliberately trigger a FIFO overflow (e.g. block the loop with a long `delay()`) and confirm `overflow_flag` shows up correctly in logged data, rather than a hang or garbage values.
- [ ] Deliberately disconnect a BLE peripheral mid-trial and confirm the central logs a marked gap rather than crashing or silently splicing.
- [ ] Deliberately point `trial_manifest.csv` at a nonexistent file and confirm `pipeline.py` fails loudly rather than skipping it.

---

## Chapter 10 — Performance Optimization

### 10.1 Objective
Address the two places performance actually matters in this system — firmware loop timing and BLE throughput — without over-optimizing parts of the pipeline where it doesn't (offline Python analysis has no hard real-time constraint, per D9).

### 10.2 Firmware loop timing

The DMP FIFO read/process cycle in Ch.2 §2.3 must complete well within one packet interval (roughly 10 ms at ~100 Hz) to avoid falling behind and triggering the overflow path in §9.2. The known risks to this budget:
- `Serial.printf()` at 115200 baud is comparatively slow for an 8-field row — fine for Tier 1 bench testing, but if you see overflow flags appearing regularly once you add BLE (Tier 2), move logging off the hot path: buffer samples and flush periodically, or drop Serial output entirely once BLE is validated and rely on the central's logged stream instead.
- BLE `notify()` calls are the more likely bottleneck at Tier 2 — calling it synchronously inside the same loop iteration as the FIFO read couples radio timing to sensor timing. If overflow flags correlate with BLE activity in your logs, decouple the two (e.g. a small ring buffer between the FIFO-read step and the BLE-notify step) rather than accepting periodic dropped packets as normal.

### 10.3 Python pipeline performance

Not a bottleneck at this project's scale (single-session trials, tens of thousands of samples) — `pandas`/`numpy`/`scipy` vectorized operations as written in Ch.4/5/8 are sufficient. Do not introduce multiprocessing, Cython, or similar for this pipeline; it would add complexity with no measurable benefit at this data volume, and there is no requirement in this document that justifies it.

### 10.4 BLE throughput (Tier 2+)

One `GaitSample` struct per DMP packet, sent as packed binary (§7.3) rather than text, is small enough (well under BLE's default ~20-byte notify payload without needing MTU negotiation) that throughput is not expected to be the limiting factor — connection interval and jitter (D12) are the actual constraint, already addressed in Ch.7.

### 10.5 Common mistakes
- Chasing Python performance work that isn't needed at this data scale instead of spending that time on the firmware loop-timing risk that actually matters (§10.2).
- Discovering BLE-correlated overflow flags and "fixing" it by lowering the DMP output rate instead of decoupling notify from the FIFO read — this silently degrades your temporal resolution project-wide to work around a structural coupling issue.

### 10.6 Validation before proceeding
- [ ] Overflow-flag rate is near zero in a Tier 1 bench trial (Serial only, no BLE).
- [ ] Overflow-flag rate is checked again once BLE is added (Tier 2) — if it increased, §10.2's decoupling fix is applied before proceeding, not deferred.

---

## Chapter 11 — Testing Strategy

### 11.1 Objective
Give every layer of this system (firmware, central, analysis) a concrete, runnable test — not a description of testing in the abstract.

### 11.2 Unit testing (Python side — `tests/`)

```python
# tests/test_resample.py
import numpy as np, pandas as pd
from analysis.resample import resample_uniform

def test_resample_preserves_endpoints():
    df = pd.DataFrame({"t_s": [0, 0.31, 0.58, 0.91], "ax": [0, 1, 2, 3],
                        "ay": [0]*4, "az": [1]*4, "gx": [0]*4, "gy": [0]*4, "gz": [0]*4})
    out = resample_uniform(df, target_hz=10)
    assert abs(out["t_s"].iloc[0] - df["t_s"].iloc[0]) < 1e-6
    assert out["t_s"].iloc[-1] <= df["t_s"].iloc[-1]

# tests/test_peak_detect.py
import numpy as np
from analysis.peak_detect import detect_steps

def test_detects_synthetic_steps():
    fs = 100
    t = np.arange(0, 20, 1/fs)
    signal = np.zeros_like(t)
    step_times = np.arange(0.5, 19, 1.0)   # 1 step/sec, 19 steps
    for st in step_times:
        idx = int(st * fs)
        signal[idx:idx+5] += np.hanning(5) * 5   # synthetic heel-strike bump
    peaks, _ = detect_steps(signal, fs, noise_std=0.1, k=4)
    assert abs(len(peaks) - len(step_times)) <= 1

# tests/test_asymmetry.py
from analysis.asymmetry import stance_asymmetry

def test_zero_asymmetry_when_equal():
    assert abs(stance_asymmetry([0.6, 0.62, 0.59], [0.6, 0.61, 0.6])) < 1.0

def test_detects_known_asymmetry():
    left = [0.65] * 5   # slightly longer stance, left side
    right = [0.60] * 5
    result = stance_asymmetry(left, right)
    assert result > 0   # sign convention: positive = left longer

# tests/test_fsr_calibration.py
from analysis.fsr_validate import calibrate_fsr_threshold

def test_threshold_between_clusters():
    unloaded = [100, 105, 98, 102]
    loaded = [900, 910, 895, 905]
    threshold = calibrate_fsr_threshold(unloaded, loaded)
    assert max(unloaded) < threshold < min(loaded)
```
Run with `pytest tests/` from the repo root. These are the tests that must pass before any change to `analysis/` is considered done — this is a regression net, not a one-time gate (see §11.6).

### 11.3 Integration testing (firmware ↔ central)

Not unit-testable in the strict sense (requires real hardware) — instead, a fixed manual integration checklist run after any firmware change:
1. Flash firmware, confirm Serial output schema matches Ch.2 §2.3 exactly (field count and order).
2. Run `central/serial_logger.py` for 10 s, confirm the output CSV has a header row and non-empty data rows.
3. (Tier 2+) Run `central/ble_central.py` against both units simultaneously for 30 s, confirm both `unit_id`s appear in output with roughly proportional row counts (a large imbalance indicates one connection is being under-served — see Ch.10 §10.2).

### 11.4 Real-world testing

This is Chapter 3's structured trial protocol, run in full (all conditions, all repeats) as the acceptance test for each tier, not a one-off demo walk. A tier is not "done" until its full trial set (§3.4, plus §8.2's FSR calibration trials for Tier 3) has been captured and scored.

### 11.5 Stress testing

| Test | Method | Pass criterion |
|---|---|---|
| Extended runtime | Full untethered walking session at the duration measured in Ch.6 §6.4 | No brownout resets, no sustained overflow-flag runs |
| Turning / non-straight-line gait | Ch.3's optional turning trial | Peak detector doesn't wildly over-count; log actual behavior even if imperfect — this is a documented limitation candidate (Ch.13/Appendix C), not a hard pass/fail gate |
| BLE range/interference | Walk trial with central at increasing distance until disconnect | Disconnect is detected and logged per §9.2/§9.3, not silently lost data |
| Rapid direction/pace change | Slow→fast→slow within one trial | Re-zero (§5.3) doesn't misfire on brief mid-trial pauses that aren't true stationary rest |

### 11.6 Edge-case testing

- Trial with zero detected steps (sensor not moving) — pipeline must not divide-by-zero in `score_trial()` (Ch.4 §4.5) when `known_count > 0` but `detected == 0`.
- FSR trial where loaded/unloaded clusters overlap (sensor fault or bad contact) — `calibrate_fsr_threshold()` should be checked against the assertion pattern in `test_threshold_between_clusters()`; if it fails on real data, that's a hardware fault to fix, not a threshold to force.
- Manifest row referencing a trial with all-overflow rows (Ch.9 §9.3) — pipeline should flag it as unusable rather than scoring 0 steps as if it were a valid detection failure.

### 11.7 Regression testing

Every time a threshold constant, filter parameter, or pairing-tolerance value changes anywhere in `analysis/`, re-run the full `pytest tests/` suite **and** re-score the entire trial set from §3.4/§8.2 (not just the trial you were debugging) before considering the change complete. Keep prior scoring results in `docs/validation_reports/` so a regression (a change that fixes one trial but degrades another) is visible by diffing reports, not just trusted from memory.

### 11.8 Common mistakes
- Treating "it passed on the trial I was looking at" as sufficient — always re-run the full trial set (§11.7).
- Writing unit tests only for the "happy path" peak detection and skipping the zero-step and overlapping-FSR-cluster edge cases in §11.6 — these are exactly the cases that will occur during real data collection.

### 11.9 Validation before proceeding
- [ ] `pytest tests/` passes with zero failures.
- [ ] Full trial set from Ch.3 (and Ch.8 for Tier 3) has been captured and scored at least once end to end.
- [ ] At least one stress test from §11.5 has been deliberately run, not assumed to be fine.

---

## Chapter 12 — Debugging Checklist

Work top to bottom; each item points back to the chapter that resolves it.

1. **No Serial output at all** → Ch.1 §1.5 (library installed correctly?) → Ch.2 §2.3 (`dmpInitialize()` return code checked?).
2. **Serial output present but all zeros / constant** → Ch.2 §2.5 (still in boot calibration loop?) → check I2C wiring continuity (Ch.2 §2.2 solder joints, not breadboard).
3. **Flat-topped peaks in `linaccel_world`** → Ch.2 §2.5 clipping check → D3 in the decision log, don't reach for `setFullScaleAccelRange()` as the fix.
4. **`overflow_flag` frequently 1** → Ch.9 §9.2 table → Ch.10 §10.2 (BLE coupling to loop timing?).
5. **Detected step count wildly wrong on one condition (e.g. fast walk) but fine on others** → Ch.4 §4.5 (per-condition scoring, not just one trial) → revisit `k` in `detect_steps` against that specific condition's noise floor.
6. **Stance times look physiologically implausible** (Ch.5 §5.6 bounds) → Ch.5 §5.5 pairing bug, or Ch.5 §5.2 wrong toe-off axis identified.
7. **Left/right asymmetry number changes drastically between two "identical" trials** → Ch.7 §7.3 jitter bound not being accounted for → measure actual connection interval, don't assume 7.5ms was achieved.
8. **Random resets during long trials** → Ch.6 §6.2 power architecture, not a software bug → check for brownout signature in logs.
9. **FSR ground-truth comparison shows large systematic offset** → Ch.8 §8.2 per-unit calibration not run, or run on a different session's static loading than the trial being compared.
10. **Pipeline crashes on a specific trial file** → Ch.9 §9.3 manifest/file mismatch or all-overflow trial → check `docs/validation_reports/` for that trial's flag status before assuming it's a code bug.

---

## Chapter 13 — Validation Checklist (Per Tier)

### Tier 1 (complete before starting Tier 2)
- [ ] All Ch.2 §2.7 items.
- [ ] All Ch.3 §3.7 items.
- [ ] All Ch.4 §4.7 items.
- [ ] All Ch.5 §5.6 items.
- [ ] All Ch.6 §6.7 items.
- [ ] Step-count accuracy reported per condition (slow/normal/fast), not as a single blended number.
- [ ] Real, measured (not estimated) runtime recorded.

### Tier 2 (adds to Tier 1, complete before starting Tier 3)
- [ ] All Ch.7 §7.6 items.
- [ ] Asymmetry number reported with a measured jitter bound, every time it's reported anywhere (including any presentation materials, Ch.14).

### Tier 3 (adds to Tier 1+2)
- [ ] All Ch.8 §8.6 items.
- [ ] FSR-vs-IMU error distribution (ms), false-positive count, and missed-detection count all reported separately.
- [ ] If SD logging or haptic feedback (Ch.8 §8.4) were built, both pass the integration checklist in Ch.11 §11.3 extended to include the new hardware.

---

## Chapter 14 — Final Polish Before Release

### 14.1 Objective
Prepare the repository and any external write-up (e.g. an SSIP-style submission) without reintroducing any of the issues this document exists to close out.

### 14.2 Repository hygiene
- `docs/bom.md` finalized with: exact i2cdevlib commit/date used (Ch.1 §1.3), per-unit toe-off axis (Ch.5 §5.2), power architecture case chosen (Ch.6 §6.2), and measured runtime (Ch.6 §6.4) — all as measured facts, not carried over from the original plan's estimates.
- `docs/validation_reports/` contains at least one full-trial-set scoring report per tier you completed (Ch.13).
- No `TODO` comments left in shipped firmware or analysis code — if something is genuinely incomplete, it belongs in Appendix C (Known Limitations) of your own write-up, stated explicitly, not left as a silent stub.

### 14.3 If presenting this (e.g. SSIP/competition submission)
- Lead with the asymmetry metric (Tier 2) as the differentiator from a plain pedometer — this was correct in the original plan and isn't changed here.
- Report your own BOM total as your cost figure. **Do not** cite a competitor's reported prototype cost as a comparison point (D15) — it was unverifiable in the source research and has been dropped from this document entirely; sourcing it yourself before using it is on you if you want that comparison.
- Report accuracy numbers (step-count, FSR-vs-IMU timing error, asymmetry) with the uncertainty bounds this document derives for each (Ch.4 §4.5, Ch.8 §8.3, Ch.7 §7.3) — an evaluator who can verify your numbers are honestly bounded will trust the rest of the submission more, not less.
- The on-device TinyML extension idea from the original plan (classifying gait abnormality patterns rather than just timing) remains a genuinely open, unbuilt extension beyond this document's scope — it is not designed here and should not be presented as implemented.

### 14.4 Common mistakes
- Polishing the presentation before the validation reports in §14.2 actually exist — the write-up should be assembled from real recorded numbers, not from what the plan predicted those numbers would be.
- Silently dropping D15's cost claim from the document but still remembering it well enough to use verbally in a presentation Q&A — treat it as fully retired, not just removed from text.

### 14.5 Validation before proceeding
- [ ] `docs/bom.md` reflects measured/chosen values, not planning estimates, for every item listed in §14.2.
- [ ] Every accuracy/asymmetry number in any external write-up has its uncertainty bound stated next to it, not in a footnote likely to be cut.

---

## Appendix A — Final End-to-End Verification Checklist

Run this once, after all target tiers are built, as a single continuous pass — not by re-checking individual chapter boxes in isolation.

1. [ ] Fresh clone of the repository, follow only `README.md` + this document, no undocumented local state — confirms nothing was "fixed" only on one machine.
2. [ ] Flash both units (Tier 2+) from scratch; both pass Ch.2's validation independently.
3. [ ] Run the full Ch.3 trial protocol on both units in one sitting.
4. [ ] (Tier 3) Run FSR calibration trials on both units in the same sitting.
5. [ ] `pytest tests/` passes with zero failures on this fresh state.
6. [ ] `python analysis/pipeline.py` processes the entire manifest with zero unhandled exceptions and produces a validation report for every trial.
7. [ ] Step-count accuracy, stance-time plausibility, asymmetry + jitter bound, and (Tier 3) FSR-vs-IMU error are all present in the generated report — cross-check against Ch.13's per-tier lists item by item.
8. [ ] A real untethered walking trial at the measured runtime duration (Ch.6 §6.4) completes with no unexplained resets and no unmarked BLE gaps.

## Appendix B — Production Readiness Checklist

*("Production" here means "ready to hand to another student/developer to build from, or submit as a finished prototype" — not an industrial/medical production standard, which this project does not target.)*

- [ ] No placeholder thresholds remain — every `height`, `k`, `still_std_threshold`, and FSR threshold in the codebase traces back to a derivation function (D8/D13), not a literal constant typed in during debugging.
- [ ] Every chapter's "Validation before proceeding" checklist is checked off, in order, with no skipped chapters.
- [ ] `docs/bom.md` is current and matches what's actually wired (Ch.14 §14.2).
- [ ] Known limitations (Appendix C) are written down, not left implicit.
- [ ] Anyone reading only this document — not the three source documents it supersedes — has everything needed to build and validate the system end to end.

## Appendix C — Known Limitations

These are technically unavoidable within this document's scope and stack (ESP32 + MPU6050 + i2cdevlib DMP + offline Python), not gaps to be silently left for later:

1. **DMP-internal accel clipping ceiling is not user-configurable** (D3). If your specific hardware clips on hard-floor or fast-pace heel strikes even after the check in Ch.2 §2.5, the only path forward within this architecture is abandoning the DMP fusion for the accel channel specifically (Ch.2 §2.5, option 2), which loses the free onboard sensor fusion this whole plan is built around.
2. **BLE connection interval is not fully firmware-controllable** (D12) — achieved synchronization precision depends partly on the central device's OS Bluetooth stack, which this document's central-side code cannot override beyond what that stack permits.
3. **Gyro bias correction is drift-*reduced*, not drift-eliminated** (D6/§5.3) — periodic re-zero during detected stationary windows improves on boot-only calibration but does not fully characterize continuous thermal drift within a session; very long trials (well beyond the ~30-minute target) would need a more sophisticated online bias model, which is out of scope here.
4. **Offline-only processing is a firm design boundary** (D9) — this document does not provide a real-time, on-device gait-event pipeline. Anyone wanting live on-shoe feedback beyond the simple BLE-triggered haptic motor in Ch.8 §8.4 needs a separate causal-filtering, on-device redesign not covered here.
5. **FSR nonlinearity is calibrated, not linearized** — Ch.8 §8.2 gives you a binary contact threshold per sensor, not a continuous, linearized force reading; if a future extension wants actual force magnitude (not just contact timing), that requires a proper FSR characterization curve per unit, which is unbuilt here.
6. **No low-battery detection** (Ch.9 §9.2) — stated as an explicit gap, not designed in this document; see that section for what building it would require.

## Appendix D — Reconciled Bill of Materials

Prices/links are planning estimates only (D17) — verify at checkout. All links below were checked as live, resolvable listings on Robu.in at the time this document's source material was reviewed; re-verify before purchase.

### Tools (one-time, not per-unit)
| Tool | Notes |
|---|---|
| Soldering iron + solder | Required from Week 2 per D14 — not deferred to Week 7–8 |
| Multimeter | Required for D16's battery-polarity check, not optional bench equipment |
| MB102 breadboard/jumper kit | For the axis-ID and initial bring-up only, before soldering |
| Hot glue gun or Velcro | Mounting + strain relief (Ch.6 §6.5) |
| Phone with 120fps+ slow-motion | Ground-truth validation cross-check (Ch.13) |

### Tier 1 BOM
| Part | Approx. price | Link |
|---|---|---|
| ESP32-WROOM-32 dev board | ~₹380–450 | robu.in/product/esp32-38pin-development-board-wifibluetooth-ultra-low-power-consumption-dual-core/ |
| MPU6050 (GY-521) | ~₹150 | robu.in/product/mpu-6050-gyro-sensor-2-accelerometer/ |
| LiPo 500mAh single cell | ~₹250 | robu.in/product/500mah-pcm-protected-micro-li-po-battery/ |
| TP4056 charger (Type-C) | ~₹40–60 | robu.in/product/tp4056-1a-li-ion-lithium-battery-charging-module-with-current-protection-type-c/ |

### Tier 2 additions (×2 for both feet)
| Part | Approx. price | Link |
|---|---|---|
| BNO055 (optional, only if not doing MPU6050-only per Ch.7 §7.2 recommendation) | ~₹1,600–1,900 each | robu.in/product/bosch-bno055-intelligent-9-axis-absolute-orientation-sensor/ |

### Tier 3 additions
| Part | Approx. price | Link |
|---|---|---|
| FSR402 (×2 per foot: heel + toe) | ~₹150–200 each | robu.in/product/force-sensor-resistor-0-5-14-7mm-pressure-sensor/ |
| MicroSD SPI module | ~₹100–150 | search "SPI microSD module" on Robu.in |
| Coin vibration motor | ~₹40–60 | search "coin vibration motor" on Robu.in |

### Firmware library
- MPU6050 DMP driver: `github.com/jrowberg/i2cdevlib` — pin the exact commit you use (Ch.1 §1.3 Step 4; D2/D3 depend on knowing which packet layout you're on).

---

*End of document. Build order: Ch.0 → Ch.1 → Ch.2 → Ch.3 → Ch.4 → Ch.5 → Ch.6 → [stop here for Tier 1] → Ch.7 → [stop here for Tier 2] → Ch.8 → Ch.9–14 apply throughout, revisit after each tier. Appendices A–D are the release gate.*