# MotorGuard TinyML v0.1 — Decision Tree Shadow MVP (2026-12-25)
**Release: HOST PASS / ESP32 VERIFY + SELFTEST pending / NOT FOR CONTROL.**

## Scope
- Board A official R4.8, Board B v0.2.8 H6b candidate and all existing protection remain unchanged. Do not install this integrated candidate before H6b.
- New independent Board A sketch `BoardA_A2_R48_TinyML/BoardA_A2_R48_TinyML.ino` calculates Shadow output after the existing publish/OBS, USB only. All 30 original non-ino files are identical to R4.8. No change to formal R35e-Y1y, profile tables, MG/1, thresholds, severity or B.
- Decision Tree trained from measured 12/20 PWM900 acquisitions. Only 436.57±5 RPM, fs 950–1050 Hz, 512 samples, quality=3, >=8 valid telemetry records, max gap <=150 ms, RPM spread <=5%, active state, valid 19 features. Sampling band includes documented 967.647 Hz loose r3; do not infer broader generalization. Other domains (including H6 279.66/203.58 RPM) abstain.
- Model input 18 vibration features from existing frozen C pipeline; current is computed/validated but excluded from training to avoid measurement/setup confounding. Tree uses only RMS-X, 1 split, 2 leaves.
- Approx. 436 RPM is outside the current 350 RPM motor protection. **Never attempt to reproduce the old 900‰ operating point on HW-1224.**

## Fastest ESP32 verification, no motor
1. Keep H6b boards on their official versions. Use a spare ESP32-S3 (recommended); if there is no spare, perform this only AFTER H6b with OUTPUT OFF, B not armed and no actuation.
2. Arduino IDE: open `TinyML_SelfTest/TinyML_SelfTest.ino`. Choose **ESP32S3 Dev Module** and correct serial port; use the board's existing USB settings. Press Verify. Save Flash/RAM report. Standalone sketch has no MG/1 or motor/sensor I/O.
3. Upload to the spare (or to Board A only after completion of H6b and with OUTPUT OFF). Open serial monitor at 115200 baud, then reset the standalone board if needed. Expect:
   `SELFTEST,match=113,total=113,tn=58,fp=0,fn=0,tp=55,elapsed_us=...,inferences=11300,sink=5500,verdict=PASS`
   Record actual elapsed_us and compile sizes. Timing is model-only on pre-extracted features, not end-to-end 512-point processing.
4. With a spare board, optionally Verify the integrated `BoardA_A2_R48_TinyML.ino` using the same core/settings as R4.8; no upload to H6b setup. On an isolated spare or de-energized Board A AFTER H6b, upload and use 500000 baud. `#TMLBOOT,v0.1,SHADOW_ONLY,PWM90_436.57RPM,NO_MG1` confirms presence. Run `r` (normal official 600 replay, 51/51; Shadow code 4 = abstain), then `a` (loose 55/55; Shadow code 1 for all 55 windows), then `x` and `i`. Do not arm Board B, do not power the motor. Shadow predictions are not transmitted. R4.8 original replay normal is 600, not the 12/20 normal at 900; standalone test covers both held-out classes.
5. If using original Board A for the optional test, restore **R4.8**, not R4.4, after completion. Verify BOOT profile SHA 0564938dd76f… and replay 51/51,55/55 at OUTPUT OFF before any later physical test.
6. Send A3 actual Verify output, SELFTEST line, and optional Shadow log. Any compile/selftest mismatch -> stop and report, no actuation.

## USB logs
`#TML,source,window_id,code,rpm,eval_us,windows,lost` (eval_us is eligibility + tree, excludes extraction and log formatting).
Codes: 0 NORMAL, 1 LOOSE, 2 ABSTAIN_QUALITY, 3 ABSTAIN_STATE, 4 ABSTAIN_DOMAIN, 5 ABSTAIN_FEATURE.
`#TMLSTAT,windows=...,lost=...` on `i` when ring has space. Shadow is nonblocking and skipped for logging when buffer reserve inadequate; read counters after `x` and ring drain. No formal counters altered. These labels are **not severity**.
Host event equality is not an ESP32 worst-case timing proof.

## Reproduce (Linux Host)
Python 3.12, numpy 2.3.5, pandas 2.2.3, scikit-learn 1.8.0, gcc/g++; no TFLite or external library required on board.
1. `python tools/extract.py /path/to/03_dataset_2026-12-20`  (original A1 Handoff needed only to re-extract; feature CSV and hashes included)
2. `python tools/train.py` (training and heldout fixed at acquisition level, CV only on training runs; no tuning on holdout)
3. `python tools/test_model.py`
4. `bash tools/regress.sh /path/to/BoardA_A2_R48` (requires untouched official sketch from R4.8 delivery). Uses original A1/A2 fake Arduino harness, sample binary fixtures and mock B. USB logs plus B event traces under results/host.
5. Verify `sha256sum -c SHA256SUMS` before changes/reproduction. The report appendix lists limits and evidence.

## MIAT 2.0 trace
Requirement: demonstrate embedded ML inference without altering verified control -> separate shadow block in FBD (post-existing A2 feature extraction/result publication, USB-only output) -> function contract/gating -> generated C implementation -> independent Python/C consistency -> Host regression and domain/fault injection -> ESP32 compile and isolated selftest (pending). No change to Phase 1–6/GRAFCET or A3 protection.
