# MotorGuard：多感測融合馬達異常診斷與自適應閉迴路保護

嵌入式系統設計 期末分組專題（NCU，2026）

ESP32-S3 雙板架構：
- **Board A（診斷）**：MPU6050 三軸振動（約 1 kHz、512 點／窗）→ 19 項特徵 → R35e-Y1y 規則診斷，經 MG/1 UART 送出診斷結果
- **Board B（控制）**：Encoder + INA219 量測、PI 轉速控制、GRAFCET 狀態機、異常降載與 fail-closed 停機保護（TB6612 驅動）

Demo 影片：https://youtu.be/14h_Qk_7Thc

## 最終凍結版本（2026-12-25）

| 模組 | 版本 | 位置 |
|---|---|---|
| Board A 正式診斷 | R4.8-candidate（R4.7-OBS + CR-H6-02 + R35e-Y1y），profile_sha `0564938dd76f57b6…` | `firmware/board_a_r4.8/` |
| Board B 控制與保護 | A3 v0.2.8 Profile 7（Strict、Grace=0、ONE_SHOT）；repo 內為預設 LOCKED 原始碼 | `firmware/board_b_a3_v0.2.8/` |
| TinyML 原型 | v0.1 Shadow（Decision Tree，只輸出 USB，不參與控制） | `firmware/tinyml_v0.1_shadow/` |
| ML 比較版 | R4.9-ML、R5.0-Hybrid Shadow（只輸出 USB，不參與控制） | `firmware/ml_comparison_r4.9_r5.0/` |

## 資料夾

```
firmware/   韌體原始碼（Arduino IDE 專案）
tools/      PC 端工具：雙板記錄工具 mg_dual_term.py、OBS 解碼與驗證
logs/       實機測試原始 log（附 SHA256SUMS 與說明）
docs/       期末報告、診斷比較報告、A2 模型報告、整理過的資料
demo/       Demo 影片說明與三軸振動疊圖產生程式
```

## 編譯環境

- **Board A**：Arduino IDE 1.8.19、ESP32 Core 2.x、Board `ESP32S3 Dev Module`；保留同資料夾的 `build_opt.h`（`-std=gnu++17`）
- **Board B**：ESP32 Core 3.3.12；交付預設為 LOCKED，需依 A3 runbook 設定 `build_profile.hpp` 才會啟用致動
- Arduino 規定 `.ino` 必須放在同名資料夾內，請直接開啟各資料夾裡的 `.ino`

## PC 記錄工具

```
python tools/pc_logging/mg_dual_term.py --a COM4 --b COM8 --baud-a 500000 --baud-b 115200 --log 檔名.log
```
指令：`a r`（Replay normal）、`a l`（LIVE）、`a x`（IDLE）、`b e`（arm）、`b s`（start）、`x`（B 停止）、`q`（離開）。log 檔為附加寫入。

## 主要結果摘要（詳見 `docs/reports/`）

- 雙板 MG/1 通訊、PI 閉迴路、24 s trial timeout、實體異常自動降載（600→450‰、約 280→203 rpm）、持續異常停機（FAULT 256）均有實機紀錄
- 降載後重新確認（h6b_confirmed）僅 Host 驗證，實機未驗證
- TinyML v0.1：ESP32 SelfTest 113/113、Shadow 重播 51/51、55/55；R4.9/R5.0 Comparison SelfTest 403/403
- 限制：正常 LIVE ≥95% 未正式驗收；R5.0 Test N 三次正常運轉均被 Rule 判異常而降載停機，振動特徵每次不同，推測與安裝狀態有關（見 logs 說明）

## 安全注意

實機測試一律 6.00 V／0.10 A 限流、兩人在場、任何 FAULT 立即切電。不要為了重現結果修改診斷門檻、Grace 或安全限制。
