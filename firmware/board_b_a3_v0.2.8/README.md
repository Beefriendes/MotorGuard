# MotorGuard Board B / A3 v0.2.8

此目錄為 2026-12-25 H6b 實機測試所對應的原始碼交付，採預設 LOCKED 設定。將 ZIP 解壓於專案根目錄即可得到 `firmware/board_b_a3_v0.2.8/`；Arduino sketch 位於 `BoardB_A3/BoardB_A3.ino`，保留同名資料夾以符合 Arduino IDE 規則。

## 版本及來源

- 原始凍結交付包：`MotorGuard_A3_H6b_v0.2.8-CANDIDATE.zip`
- 原始交付包 SHA256：`bd07706114ad860f777bdba6879bb47a0c22312edf12965239aee6cc807bc444`
- 本次交付的 21 份 sketch 與 source files 均直接取自凍結交付包，逐檔位元相同，未更動程式邏輯。
- H6b 現場回報的 BOOT：`A3 v0.2.8 REAL_PI_H6B,STRICT=1,TRIAL_MS=24000,REQUAL_MS=4000,ONE_SHOT=1`；`A3_BUILD,v0.2.8,profile=7,real_pi=1,h6b=1`。
- 現場實測採 Profile 7；本交付保留原始預設 Profile 3 (REAL_COMMISSIONING_LOCKED)，不啟用 PI/H6b release。交付的是對應的源碼版本，不是現場燒錄 binary；未取得現場 binary 進行位元比對。

## 編譯與驗證

- Arduino IDE，ESP32S3 Dev Module，Arduino-ESP32 core 3.x；保留原先 `build_opt.h` 的 GNU C++17 設定。
- 預設 Strict，REAL Transition Grace = 0。
- 可在本目錄執行 `sha256sum -c SHA256SUMS` 核對所有原始碼。
- 本次僅整理原始碼與檔案完整性，未重新編譯、燒錄或運轉硬體。

## 補充：12/25 現場燒錄時的設定

現場實測時，`BoardB_A3/build_profile.hpp` 改成以下設定後才燒錄（交付版仍維持 LOCKED，請勿直接提交解鎖設定）：
```
#define MG_HAL_PROFILE MG_PROFILE_REAL_PI_H6B
#define MG_REAL_H6B_RELEASE 1
#define MG_REAL_PI_RELEASE 0
#define MG_REAL_TRANSITION_GRACE 0
#define MG_REAL_ENCODER_SIGN 1
```
