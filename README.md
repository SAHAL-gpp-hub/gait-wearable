# Gait Wearable

Hardware and DSP architecture specification for a wearable gait-tracking device.

**Status:** `IN DEVELOPMENT` (specification-only on GitHub HEAD) · **Licence:** All rights reserved

## Overview
Gait Wearable hosts a `77.7 KB` product requirements and architecture specification (`prd.md`) alongside Python dependency definitions (`requirements.txt`). At GitHub HEAD `29cc1d1`, `38` of `41` tracked firmware, analysis, test, and documentation files are `0`-byte scaffolds, and zero trial recordings exist in `data/`. No hardware claims, clinical interpretations, or DSP waveform outputs are published until real implementation and consented recordings are verified.

## Key Capabilities
- **Architecture Specification:** [`prd.md`](https://github.com/SAHAL-gpp-hub/gait-wearable/blob/29cc1d1/prd.md) (`77.7 KB`) defines sensor acquisition, transport, and planned DSP pipeline requirements.
- **Dependency Definitions:** [`requirements.txt`](https://github.com/SAHAL-gpp-hub/gait-wearable/blob/29cc1d1/requirements.txt) specifies planned Python analysis packages.

## Architecture (Planned)
```mermaid
flowchart LR
  IMU["Wearable IMU Sensor (Planned)"] -->|"BLE / Serial (Planned)"| DSP["Python DSP Pipeline (Planned)"]
```

## Stack
- **Documentation & Environment:** Markdown PRD (`prd.md`), Python `requirements.txt`

## Visuals & Demo
- None published (`38/41` module files are `0`-byte scaffolds; no clinical or waveform images claimed).

## Run It
> `ci.yml` (`29420286749`) fails on empty module scaffolds. Setup and test commands will be added once firmware and Python analysis modules are pushed.

## Project Structure
- [`prd.md`](https://github.com/SAHAL-gpp-hub/gait-wearable/blob/29cc1d1/prd.md) — `77.7 KB` system specification
- [`requirements.txt`](https://github.com/SAHAL-gpp-hub/gait-wearable/blob/29cc1d1/requirements.txt) — Python package manifest
- [`data/trial_manifest.csv`](https://github.com/SAHAL-gpp-hub/gait-wearable/blob/29cc1d1/data/trial_manifest.csv) — Empty (`0` bytes; zero subject recordings present)

## Status and Known Limitations
- Repository contains specification and empty scaffolds only; no runnable firmware, DSP code, or consented waveform recordings exist on `main`.
- Any future `data/` uploads require explicit subject consent verification before publication.

## Licence
All rights reserved.

Last verified: 2026-12-11
