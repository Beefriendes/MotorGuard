# MotorGuard：多感測融合馬達異常診斷與自適應閉迴路保護

嵌入式系統設計 期末分組專題（NCU，2026）

Demo 影片：https://youtu.be/14h_Qk_7Thc

## 專題在做什麼

用兩塊 ESP32-S3 讓直流馬達「邊轉邊自我檢查」：一塊板子負責聽振動、判斷馬達是否異常，另一塊負責控制轉速。判斷到異常時，系統會先自動降速；異常持續就安全停機。

![系統架構](docs/images/architecture.png)

- **Board A（診斷）**：以約 1 kHz 讀取三軸振動，每 512 點算一次 19 項特徵（RMS、頻譜等），和正常運轉的特徵範圍（Profile）比對，輸出「正常／警告／異常」。
- **Board B（控制）**：PI 控制轉速，用狀態機管理啟動、運轉、降載、停機。收到連續異常時降速（600‰→450‰ PWM，約 280→203 rpm），異常持續或通訊中斷則停機鎖定（FAULT），需人工處理才能重啟。
- **TinyML**：另外把一個小型決策樹模型部署在 Board A 上，與規則式診斷並行比較。它只輸出到電腦記錄，**不參與控制**。

## 分工

本專題依 MIAT 方法把系統拆成三個功能模組，組內也照模組分工（報告與檔名中的 A1／A2／A3 指的就是這三個模組）：

| 模組 | 負責內容 |
|---|---|
| A1 感測取樣 | MPU6050 讀取與取樣品質、PC 記錄工具、實機測試與資料收集 |
| A2 特徵與診斷 | 19 項振動特徵、規則式診斷方法與正常範圍 Profile 建模、誤報改善 |
| A3 控制與保護 | Board B 轉速控制、狀態機、降載與停機保護、雙板通訊協定、系統整合審查與期末報告 |

## 資料夾

```
firmware/   韌體原始碼（Arduino IDE 專案）
  board_a_r4.8/            Board A 正式診斷版
  board_b_a3_v0.2.8/       Board B 控制與保護版
  tinyml_v0.1_shadow/      TinyML 第一版（只記錄，不控制）
  ml_comparison_r4.9_r5.0/ 規則式 vs TinyML vs 混合診斷的比較版
tools/      PC 端工具：雙板記錄工具 mg_dual_term.py 等
logs/       2026-12-25 實機測試原始 log（附說明與 SHA256）
docs/       期末報告（純 LLM 版、MIAT＋LLM 協作版）、診斷比較報告、整理過的資料
demo/       Demo 影片說明與三軸振動曲線疊圖程式
```

## 最終版本（2026-12-25 凍結）

| 模組 | 版本 | 說明 |
|---|---|---|
| Board A 診斷 | R4.8 | 規則式診斷正式版 |
| Board B 控制 | v0.2.8 | 實測時用 Profile 7（嚴格模式、一次性降載、24 秒試運轉）；repo 內預設為鎖定設定，燒進去馬達不會轉 |
| TinyML | v0.1、R4.9-ML、R5.0-Hybrid | 實驗版，只輸出到電腦，不影響控制 |

## 編譯環境

- **Board A**：Arduino IDE 1.8.19、ESP32 Core 2.x、Board 選 `ESP32S3 Dev Module`；同資料夾的 `build_opt.h` 需保留（C++17）
- **Board B**：ESP32 Core 3.3.12；預設鎖定，要讓馬達轉動需依 `firmware/board_b_a3_v0.2.8/README.md` 修改設定
- Arduino 規定 `.ino` 要放在同名資料夾內，請直接開啟各資料夾裡的 `.ino`

## PC 記錄工具

```
python tools/pc_logging/mg_dual_term.py --a COM4 --b COM8 --baud-a 500000 --baud-b 115200 --log 檔名.log
```
同時記錄兩塊板子的輸出。常用指令：`a r`（Board A 用預錄正常資料啟動）、`a l`（切換成即時感測）、`b e`／`b s`（Board B 準備／啟動馬達）、`x`（停止）、`q`（離開）。

## 測試結果圖

所有圖都由實機 log 產生，說明與重新產生方式見 [`docs/figures/`](docs/figures/)。

**PI 轉速控制**：啟動後約 1.5 s 升到 270 rpm 以上，之後穩定在目標 279.7 rpm 附近，直到 24 s 試運轉結束自動停機。

![PI 轉速控制](docs/figures/01_pi_speed_control.png)

**減速（降載）測試**：手機鬧鐘震動使 Z 軸振動升高，Board A 判定警告後，Board B 自動降速到約 203 rpm；異常持續，再保護停機。

![減速測試](docs/figures/02_derate_test.png)

**三軸感測器測試**：同樣 280 rpm 下，手機震動時 Z 軸振動明顯高於正常運轉，X 軸略升，Y 軸反而略低。

![三軸感測器測試](docs/figures/03_triaxial_sensor_test.png)

**Board A 即時性**：每個分析窗的特徵計算＋診斷約 95 ms，只占每窗可用時間（約 511 ms）的 1/5。

![Board A 即時性](docs/figures/04_board_a_timing.png)

## 期末報告

- [純 LLM 生成版](docs/reports/MotorGuard_LLM.pdf)
- [MIAT 方法論＋LLM 協作版](docs/reports/MotorGuard_MIAT_LLM.pdf)（第 7 章為純 LLM 生成與 MIAT 方法論＋LLM 協作的比較）

## 主要結果（詳見 `docs/reports/`）

![Demo 截圖：異常振動、降載與停機](docs/images/demo_overlay.jpg)

*Demo 影片截圖。左上角曲線是後製疊上的三軸振動數值，數值取自同次試驗的原始 log（`logs/2026-12-25/MVP_H6b_VIB_20261225.log`），不是板子上的即時畫面。圖中可以看到：診斷異常 → 降速（降載）→ 異常持續 → 保護停機。*

- **有實機紀錄**：雙板通訊、PI 轉速控制、試運轉逾時停機、偵測到異常振動後自動降速，以及異常持續時停機。
- **只在電腦模擬驗證**：降速後重新確認狀態的流程，沒有實機驗證。
- **TinyML**：板上自我測試 113/113 通過，重播資料 51/51、55/55 與電腦端結果一致；比較版自我測試 403/403。
- **限制**：「正常運轉 ≥95% 判正常」沒有正式達標。最後三次正常運轉都被規則式診斷誤判成異常，而且每次的振動特徵都不同，推測和感測器的安裝狀態，以及規則對正常變動太敏感有關。TinyML 在其中兩次判斷正確。

## 安全注意

實機測試一律 6.00 V／0.10 A 限流、兩人在場、任何停機鎖定（FAULT）立即切電。不要為了重現結果放寬診斷門檻或安全限制。
