# MotorGuard 多感測融合馬達異常診斷與自適應閉迴路保護
**嵌入式系統設計｜期末分組專題 A3：馬達控制與安全保護**  
2026 年 12 月 25 日｜最終 MVP 凍結版 v1.0（現場結果已納入；待補原始證據附件）

## 摘要

本專題以 ESP32-S3 雙板架構整合振動、轉速與電源遙測，依 MIAT 2.0 建立階層式 GRAFCET、controller、datapath 與 HAL，實現多感測診斷、受限 PI 轉速控制及 fail-closed 保護。H6b v0.2.8 完成 Host 16/16；第一次實機未觸發降載，但 24 s 截止保護有效。兩次手機外部振動試驗（VIB、VIB2）實體確認連續有效異常診斷驅動 duty 由 600‰ 降至 450‰，轉速從約 280 降至 203 rpm，異常持續時觸發 FAULT 256 並停止。VIB2 在 START 後 14.90 s 停機，而非 24 s timeout。正常 LIVE 的正式驗收及降載後重新確認未完成；兩次 VIB 缺少震動前正常 LIVE 基準，也存在晚停等操作偏差。TinyML 另以舊 436.57±5 rpm 資料訓練 Decision Tree，留出視窗 113/113 正確、Python/C 392/392 一致、Host 整合回歸 8/8；現場回報 ESP32 SelfTest、Shadow 模式、R4.8 還原均 PASS，板端完整原始 Log 與編譯／推論時間數據待附件核對。TinyML 不參與正式控制。最終凍結 Board A R4.8、Board B v0.2.8 Profile 7，以及獨立 TinyML v0.1 Shadow；不再致動重試。

## 一、問題描述與設計目標

傳統固定 PWM 不會依電壓、負載與暖機改變自動補償，且單一感測值難以區分正常波動與故障。MotorGuard 由 Board A 收集振動和 Board B 遙測、計算 19 項特徵；Board B 根據具 freshness 的診斷結果及本地量測決定輸出。A3 目標為精準速度控制、受限降載及 fail-closed 保護，不因診斷過渡期犧牲本地安全。

| 需求 | 驗收定義 |
|---|---|
| 量測完整性 | encoder RPM、INA219 電壓／電流有效且新鮮 |
| 正常速度控制 | 279.66 ±2 rpm（R35e 正常錨點 ±5） |
| 降載速度控制 | 203.58 ±2 rpm（降載錨點 ±5），duty ≤450‰ 且不回升 |
| 跨板診斷 | 正確 session／run／sequence／telemetry reference；初次 2500 ms、後續 1500 ms，heartbeat 500 ms |
| LIVE 正常驗收 | ≥20 完整窗，≥95% NORMAL，無有效警告及品質錯誤 |
| 停機 | STOP、嚴重異常、持續異常、逾時、本地保護或試驗截止觸發，輸出歸零且不自動重啟 |
| TinyML 可行性 | 既有實測資料訓練、Python/C 一致性、ESP32 無致動 SelfTest 與 Shadow 重播；不改正式診斷與致動 |

## 二、方法與工具

採 MIAT 2.0 流程：需求與問題定義 → IDEF0/ICOM 功能分解 → FBD 資料流 → 階層式 GRAFCET 離散事件行為 → controller 合成 → datapath/HAL → Host／API shim → 實體整合。A3 原 Phase 1–6 及 Demo 版本凍結，新功能以獨立候選版實作、變更記錄與 SHA256 管理。工具為 C/C++17、Python、g++、Arduino IDE、ESP32 Core（B 3.3.12；A 原有 2.x）、雙板 USB 記錄與 MG/1 UART。Host 測試不等同 ESP32 編譯或真實硬體。
 
## 三、系統設計

### 3.1 架構與模組
```
 Board A (Diagnosis)                       Board B (Control)
 MPU6050 → A1 取樣品質 → A2 R35e-Y1y       A31 encoder + INA219 → F1
                 ↑                           │               ↓
                 │       MG/1 UART           │   A33 監督／保護 → F3
                 └────── TELEMETRY ──────────┤               ↓
                  ── DIAGNOSIS_RESULT ──────→│   A34 GRAFCET → F4/F6
                  ←────── HEARTBEAT ────────→│               ↓
                                             └── A32 PI + A323/A324
                                                 → F5 PWM / STBY → TB6612 → Motor
```
- A1：MPU6050、約 1 kHz、512 samples／窗、FIFO／I2C 品質及 GAP。
- A2：19 項特徵、R35d 方法與 R35e Profile；R4.8 一行 Y RMS 方向修正，X/Z 規則、Profile 表與錨點不變；約 95 ms 每窗既有計算測量，非最壞界限。
- A31：840 CPR、50 ms encoder 取樣，量測時間與有效位元；INA219 提供電流與電壓。
- A32：參考值 ramp、PI、anti-windup、PWM 限制及實際輸出，與 HAL 分離。
- A33：MG/1 心跳、診斷 freshness 與遙測 reference；本地安全 veto 優先。
- A34：BOOT/IDLE/STARTUP/NORMAL/WARNING/DERATING/FAULT_LATCHED。停止／故障優先於一般轉移。
- TinyML v0.1（獨立候選版）：既有 A2 特徵 → 資料品質及工作域 gate → Decision Tree → USB Shadow 記錄；不映射 severity、不連接 MG/1 或 A3。正式 R4.8 不包含 Shadow。

### 3.2 GRAFCET 與安全控制
```
BOOT → IDLE → STARTUP → NORMAL
                  ↓         ↓
                  └────→ WARNING ────(連續有效 sev2 ×2)──→ DERATING
                         │   ↑                         │
                         └───┘ 兩筆正常恢復 NORMAL     ├─正常：保持降載
                                                      └─持續異常：FAULT
任何運轉狀態 ── STOP → IDLE；嚴重／本地／逾時 → FAULT_LATCHED
```
Profile 6（v0.2.7）為正常 PI commissioning，任何有效 severity1–3 即停（reason8192，可與 SEVERE OR）。Profile 7（v0.2.8）為 H6b 專用候選，恢復原 GRAFCET 的分級 WARNING／DERATING 流程；不改 profile6。降載後 1 s 起兩個連續 severity2 觸發 PERSISTENT 256。severity3 立即停。禁止自動回升，試驗一次性，START 起 24 s 截止。

### 3.3 PI 與操作限制
離散速度控制採增量 PI（D=0，避免量化雜訊）。起動 Kp=2.5，穩態 Kp=1.25，Ki=6，50 ms；正常目標 279.66 rpm；四筆 RPM 估測用于穩態控制，安全與遙測維持 raw RPM。參考斜率 250 rpm/s、duty 上升斜率 1000‰/s。控制器由上一筆已確認輸出、誤差變化、積分、前饋與飽和上下限算出新輸出。降載採前饋、回授確認及單向調降，不因轉速偏低提高 duty。600‰/450‰、350 rpm、100 mA、4800–6100 mV、堵轉、45 s 原 HAL 限制均保留。24 s 截止由 A3/HAL 檢查，不是獨立硬體 watchdog；實驗使用獨立的限流電源與人工 OUTPUT OFF。
 
### 3.4 H6b 重新確認
低速段 raw RPM 必須連續 512 ms 位於 198.58–208.58 rpm，再接受兩筆有效 NORMAL 且參照穩定後兩個更新的 telemetry reference，記錄 h6b_confirmed。4 s 仍未完成即 FAULT 16384；這是額外停止上限，不是 4000 ms Grace。Strict 1500 ms 逾時仍優先，若 A2 在過渡期沒有可送的診斷，停機為正確 fail-closed 結果。此確認是 A3 端 evidence flag，不證明診斷所使用的整個 A2 原始視窗或真實故障標籤。

## 四、程式碼與軟體合成

| 模組 | 實作檔案（BoardB_A3/src/） |
|---|---|
| Controller/GRAFCET | controller/controller.cpp、generated_grafcet.hpp |
| A31/A32/A33/A34 與資料介面 | datapath/datapath.hpp、datapath.cpp |
| PI | datapath/phase7_pi_mock.hpp（沿用 v0.2.6／v0.2.7 的 bounded law） |
| MG/1 | datapath/mg1.cpp、mg1.hpp |
| 硬體驅動 | hal/esp32_hal.cpp、esp32_hal.hpp、real_motor_limits.hpp |
| 候選選擇 | BoardB_A3.ino、build_profile.hpp、build_opt.h |

v0.2.8 新增 profile7 與獨立 release gate（未核准不能編譯啟用），保留預設 locked；變動在 build profile、sketch、datapath。HAL、PI law、MG/1、controller/GRAFCET、R4.8 原版保持不變。重新確認計數不延長 freshness，也不偽造診斷或更改協定。各版本分開封存，便於回退及對照。實際組裝版 v0.2.8 Profile 7 曾編譯並燒錄，BOOT 已於現場記錄核對；交付 ZIP 預設仍 LOCKED，不應為重現文獻數據自行解鎖致動。

## 五、實驗與軟硬體整合驗證

### 5.1 實體 Demo 與演算法證據
| 階段 | 結果 |
|---|---|
| R4.4 Demo replay | Normal 58/58，Loose 55/55；重播一致性，非 LIVE accuracy |
| H4a FixedDuty REAL | 600‰ 穩定運轉及停止，轉速約 273.7 rpm，未達當時 287 rpm |
| R35e HW-1224 正式驗證 | 450 r4b 92.3%、600 r6_3 74.5%、600 r7 96.1%，1/3 運轉達95%，正式 FAIL |
| H6a-S R4.7 | Strict 切換間隔 1.17s；8窗 NORMAL 2、PENDING 5、WARNING1；正常馬達誤報後降載／FAULT256 |
| H6a-OBS | 691窗完整；D600 6/19 NORMAL、D450 14/14；運轉超過40s試驗上限及晚停等程序偏差，不能作 H6a/H6b PASS |
| R4.8 Y1y 離線 | 同一調參資料 D600 19/19，D450 14/14；r6_3/r7 判定不變；Replay51/51、55/55 |
| Y1y 代理異常檢查 | 12/20 舊 R35d 172窗相對原規則新增漏報0，非新錨點真實故障驗證 |

### 5.2 REAL PI 實機 (R4.8 + v0.2.7)
依 A1 回報，無致動 159 靜止窗 0 超標，Replay 51/51、55/55，MPU/遺失/CRC/tx_short 無新增；B bad=10 未增。Core 3.3.12 Profile6 Verify 342536 bytes Flash (26%)、31304 bytes Global RAM (9%)；A R4.8 Verify 658537 bytes Flash (50%)、113420 bytes Global RAM (34%)。

| t 自 START | 觀察 |
|---:|---|
| 0.36 s | B state2 NORMAL （Replay 輔助） |
| 1.1 s | duty 達600‰，此後飽和 |
| 3–10.5 s | RPM mean 275.1，range 270.0–278.6 |
| 10.56 s | 切換 LIVE（超過原 10 s 最晚 gate） |
| 11.20 s | 第一 LIVE window1086 PENDING_WARNING／sev1，同軸規則；Y RMS HIGH 0.0465、f1_y LOW、f2_y HIGH、Z RMS HIGH 0.349 |
| 11.24 s | B FAULT8192，duty0/output_cmd0/hal_fault0 |
| 23.2 s | 操作者按 x，並非真正停止時刻 |

PI 誤差 275.1−279.66=−4.56 rpm (−1.63%)，未達 ±2 rpm；600‰ 已飽和，不以增益調整或提高電源／上限掩蓋。LIVE 1窗且非 NORMAL，不達 ≥20 窗與 95%。警告到 FAULT 的回報時間差約40 ms（未獨立重建同一時間軸／不視為最壞 latency），保護功能動作證據成立，並無有效證據支持真實故障偵測。紀錄工具中斷34s、晚切換及末窗截斷；validator 4 errors，板端遺失計數0不代表PC log完整。最新數字來自 A1 的回報，而非 A3 已獨立讀取完整原始 log。維持 FAULT，不重跑 H6a。

### 5.3 H6b v0.2.8 Host
由真實 Board B sketch 與 HAL 編譯至 Host API shim，使用合成 encoder、INA219 和 MG/1 peer。回授 plant 為簡化模型；並非實體或完整 R4.8 LIVE classifier。使用人工 severity 0→1→2→2 觸發降載，在低速帶外模擬缺窗，低速正常／持續異常／嚴重異常及逾時分別驗證。每掃描檢查 duty≤450 且不回升、STBY/PWM 停機狀態與禁止再次啟動。結果見 results/v028/。

 
| Host plant | 降載重新確認所需時間 | 穩態 RPM 平均 | 誤差 | RPM 範圍 | 最終 duty |
|---|---:|---:|---:|---|---:|
| Nominal (450‰→209, 600‰→287 rpm) | 1.536 s | 203.857 | +0.277 | 202.857–204.286 | 439‰ |
| HW-1224 近似 (450‰→203.58, 600‰→275.1 rpm) | 2.048 s | 203.429 | −0.151 | 202.857–204.286 | 450‰ |

表中時間是兩筆合成正常結果的重新確認完成時間，不是無診斷間隔；合成 peer 會在低速條件合格後送資料，Strict 仍生效。計算精準度僅適用於這兩種假設 plant；不是實機保證。

| 測試群 | 結果 |
|---|---|
| 原 GRAFCET／Host regression | 40/40；執行 44/45 transitions |
| 舊版 Arduino API shim | PASS |
| Profile6 既有首次警告即停與9情境 | 9/9 |
| Profile7 新增 | 16/16，另 compile-time release HOLD 拒絕 |
| 正常降載與恢復、HW近似 plant、24s截止 | PASS |
| 持續 severity2 | FAULT256 |
| severity3（normal/derating） | FAULT128 |
| Strict 診斷 blackout | FAULT16，1500ms |
| heartbeat失聯／供電異常／過流 | 分別 FAULT8／1／1 |
| 低速無法到達且正常訊息仍來 | FAULT16384，降載後4000ms |
| 舊 telemetry／重複 telemetry reference | 不認列重新確認，最終 FAULT16 |
| 單次 sev1 後正常／USB STOP | 正常狀態轉移及停止 |
| STARTUP 未診斷 | FAULT32，2500ms |
| 24s 絕對 deadline | FAULT4097 (4096|1)，輸出為0 |

### 5.4 H6b v0.2.8 實機（R4.8 + Profile 7）

測試條件：原 HW-1224、6.00 V／0.10 A 限流、Strict、Grace=0、trial 24 s、重新確認 4 s、one-shot；正式診斷仍為 R35e-Y1y。三次實驗分別保留，未以重新試驗取代失敗證據。VIB 與 VIB2 用手機外部震動作受控刺激，不等同已確認的真實馬達鬆脫或其他內部故障。

| 指標 | H6b 初次 | VIB | VIB2（錄影） |
|---|---|---|---|
| LIVE 診斷 | 19/24 NORMAL、5 PENDING、無 sev2 | 未建立震動前兩窗 NORMAL；w197–198 PENDING、w199–200 WARNING | 未建立震動前兩窗 NORMAL；w182–183 PENDING、w184–185 WARNING |
| 降載 | NOT_TRIGGERED，未進 state4 | state4／trial 10.983 s；600→450‰ | state4／START+12.37 s；600→450‰ |
| 降載後 RPM | 無 | 201.4–205.7（B console） | 200.0–205.7（回報） |
| h6b_confirmed | 0 | 0 | 0 |
| 終止 | 24.0 s FAULT4097（TRIAL_LIMIT\|LOCAL） | trial 13.548 s FAULT256（PERSISTENT） | 14.90 s FAULT256（PERSISTENT） |
| 實體保護 | 逾時停機 PASS | 降載＋持續異常停機 PASS | 降載＋持續異常停機 PASS |
| 證據來源 | A1/A2 現場回報 | 已獨立讀取貼附 Log 18,972 行 | A1/A2 完整 Log 摘要回報（8,146 行，原檔待附） |

**VIB2 時間軸（依團隊完整 log 摘要）：**

| t 自 PC START | 事件 |
|---:|---|
| 10.12 s | 切換 LIVE，晚於 10 s gate |
| 10.79 s | 第一 LIVE w182 已為 PENDING，rms_z 0.65 m/s² |
| 12.37 s | w184、185 連續有效 sev2，B 進 DERATING、target203.58 rpm、duty 上限450‰ |
| 12.37–14.90 s | 低速約203 rpm；w187–190 仍 PENDING/WARNING，h6b_normals=0 |
| 14.90 s | FAULT256，duty0、output_cmd0；回報 0.5 s 內實際轉速歸零 |
| 71.96 s | 操作者補送 x |
| 約73.3 s | OUTPUT OFF（mV=0），其後 a x、a i、b ?；A IDLE、B state5/reason256 保留 |

正常目標279.66 rpm，第一次 H6b 的視窗平均轉速279–280 rpm（最大目標誤差約0.66 rpm / 0.24%，非逐次 raw RPM 最大誤差），此段 duty 飽和600‰。VIB2 約280→203 rpm，降速約27.5%，控制器依異常縮小 duty 上限且無回升。VIB2 的 RPM 範圍200.0–205.7並非全數落入203.58±2 rpm，無足夠資料證明低速穩態精度；也不能把單次飽和運轉值作為 PI 負載調節驗收。

**停止原因判讀：** 原始碼 reason 4096=TRIAL_LIMIT、1=LOCAL，HAL 到24 s會 trip，故4097可同時成立。reason256=PERSISTENT：DERATING至少1 s後連續兩筆有效severity2觸發。VIB及VIB2均早於24 s停止，確定不是計時截止。FAULT後診斷UNKNOWN而非NORMAL；VIB2最終OUTPUT OFF、rpm0、duty0、output_cmd0、mV0，hal_fault0。VIB2回報 i2c_err=0、OBS及#OLOST=0、bad=2不增加、illegal=0、gap_max=9ms、mpu_discard=1及停機後run_rej=1；計數不宜概括為完全無變化。

**操作與效度限制：** 第一次 H6b 的 a l 在11.3 s，未於16/22 s按規定人工停止，而由24 s保護停機；OUTPUT約32.8 s才關。VIB與VIB2均缺乏外部刺激前的正常 LIVE 基準或精確震動開始／關閉時標，無法由分類結果單獨確認刺激的因果效應或真實故障分類準確率。VIB2 降載後震動未立即消除的操作回報與 RMS 持續上升／波動一致，但不能僅由 RMS 判定唯一原因。VIB2 第14.9 s已停機，OUTPUT約73.3 s才關閉（延後約58.4 s），嚴重程序偏差；該段雖有軟體鎖存停機證據，不能作為符合所有安全操作規範的驗收。最終認列自動降載及持續異常停機功能 PASS，整體 H6b 為部分驗收；重新確認路徑僅 Host PASS，不再追加實機重試。

### 5.5 TinyML v0.1：獨立 Decision Tree 與 ESP32 Shadow 驗證

TinyML 是獨立功能 MVP，不是 v0.2.8 的正式診斷來源。既有12/20舊900‰實測資料依整次運轉切分；正常r1/r2/r4共174窗、loose r2/r4共105窗用於訓練，共279窗；正常r3 58窗與loose r3 55窗共113窗留出。排除loose r4 w27–37共11個已知／疑似FIFO錯位窗、1品質不合格窗與7無context尾窗。每窗512點重新用凍結R4.8 C管線計算19項特徵；模型使用18項振動特徵、排除電流以降低配置混淆。模型以運轉為單位作2-fold CV，未用留出組調參，類別與運轉等權。決策樹深度1、3節點、2葉節點，學得門檻 RMS-X≤0.044286889955401421 m/s² 判 NORMAL，否則 LOOSE。C 輸出無heap、無需TFLite；門檻為學習結果，不是保護參數。

| 指標 | 結果 |
|---|---|
| 訓練組 | 242/279＝86.74%，TN141／FP33／FN4／TP101 |
| 2-fold train group CV balanced accuracy | 平均87.07%，兩fold為74.14%、100% |
| 留出組（Host） | 113/113＝100%，TN58／FP0／FN0／TP55 |
| Python/C | 392/392一致 |
| Shadow eligibility及異常注入 | 14/14 PASS |
| R4.8 未修改原檔 | 30/30 非ino檔案相同；僅另存 ino 與新增Shadow程式 |
| Host 整合 | 8/8，Board B 事件與正式診斷TX相同 |
| ESP32 SelfTest | 現場回報 PASS（獨立113筆fixture；完整SELFTEST列及Verify待附核對） |
| ESP32 Shadow | 現場回報 PASS（Normal/Loose replay及Shadow gate，原始Log待附核對） |
| 恢復R4.8 | 現場回報 PASS；BOOT profile_sha=0564938dd76f57b6…、mpu=ok；無#TMLBOOT/#TML；a x後 IDLE |
| 板端Flash/RAM/推論時間 | 待實際編譯輸出、elapsed_us；不得以Host x86大小或預期值當實測 |

目前模型工作域僅436.57±5 rpm，fs950–1050Hz、512 samples、q=3、遙測≥8、gap≤150ms、RPM spread≤5%、active state及有效特徵；279.66/203.58 rpm必須ABSTAIN。436 rpm是歷史資料而非本次實機轉速，超過當前350rpm限制，不應實體重現。影子輸出只寫USB，正式MG/1和A3保護皆不變。113個相鄰窗並非113個獨立樣本，僅來自兩次舊錄製；loose r3亦曾用於Demo重播，訓練外獨立不等於新硬體或新故障。100%不是LIVE準確率。新錨點異常樣本不足，TinyML部署可行性完成，但不認列為正式故障辨識或控制功能。

### 5.6 最終驗收矩陣

| 項目 | 實機 | Host / 離線 | 結論 |
|---|---|---|---|
| Demo fixed duty、MG/1、實體停機 | 已驗證 | PASS | 完成 |
| PI 在板端運作 | 已執行；v0.2.7未達目標、v0.2.8個別正常段接近目標，均飽和 | PASS | 功能完成，精度及負載調節未完整驗收 |
| 正常 LIVE ≥95% | 19/24=79.17%（第一次H6b） | Y1y調參19/19，非獨立 | 未正式驗收 |
| H6b 異常至降載 | VIB／VIB2兩次 state4 | v0.2.8 16/16 | 功能 PASS |
| 持續異常停機 | VIB／VIB2兩次 FAULT256、輸出0 | PASS | 功能 PASS |
| trial timeout | 初次 H6b 24s FAULT4097 | PASS | 功能 PASS |
| H6b 低速重新確認 | 兩次均h6b_confirmed=0 | 合成plant PASS | 實機未驗證 |
| 真實故障靈敏度 | 新錨點缺少足夠正常／異常獨立資料 | R35d代理、合成掃描 | 未驗收 |
| TinyML v0.1 Shadow | SelfTest/Shadow/Restore，團隊回報PASS | 113/113留出、392/392 C parity、8/8整合 | 板端功能可行性完成（原始Log待附）；非正式安全診斷 |
| 實機安全操作程序 | 多次時間／停止偏差 | 不適用 | 必須如實揭露 |

## 六、結論與未來工作

本專題依 MIAT 2.0 模組分解、離散事件建模及 controller/datapath 分離，完成雙板UART、速度回授與安全控制鏈。最新實體VIB及VIB2兩次展示異常被接收、duty600→450‰、約280→203 rpm及異常持續時FAULT256停止，區別於24 s逾時保護；證明實體異常訊息至致動控制鏈可運作。但外部振動不等於馬達鬆脫，正常LIVE正式驗收、異常泛化與低速重新確認未完成。操作偏差不予掩蓋。獨立TinyML決策樹原型完成Host測試及現場回報ESP32部署三階段，未接入正式保護鏈。未來工作著重在新工作點可靠獨立資料、降載後正常重新確認、PI無飽和的控制精度驗收與受控測試操作安全，不需為報告重啟馬達或更改保護邏輯。

## 七、凍結與證據交付

**凍結日期：2026-12-25；現場最後狀態依回報：Board A R4.8、A IDLE、mpu OK，Board B v0.2.8 Profile7 state5 FAULT256、peer1、rpm0、duty0、output_cmd0、mV0。OUTPUT OFF，FAULT保留。** 使用者與團隊確認後不再修改/重燒/重跑；原始碼、Log和影片追加封存，不覆蓋。

| 版本 | 用途 |
|---|---|
| Board A R4.8-candidate／R35e-Y1y，profile_sha=0564938dd76f57b6… | 正式診斷及目前實際恢復版本 |
| Board B A3 v0.2.8 Profile 7，Strict/Grace0/ONE_SHOT | 最終實機候選控制版本，ZIP預設仍LOCKED |
| TinyML v0.1 SHADOW candidate（含Standalone SelfTest） | 獨立板端ML可行性與Shadow驗證，正式板已回復R4.8 |
| R4.4 ＋ 既有 Phase1–6 Demo | 歷史凍結版保留，不重做 |

### 實驗證據索引（附件待齊備，不得用預期值補空欄）
- 初次 H6b：MVP_H6b_LIVE_20261225.log，SHA256摘要 ad086712…05d2、7720行（團隊回報）。
- VIB：MVP_H6b_VIB_20261225.log；貼附副本「貼上的文字 (1)(1).txt」已獨立讀取，18,972行；該副本含前次FAULT、重開機與本次完整運轉、停機後遙測。
- VIB2：MVP_H6b_VIB2_20261225.log，完整版SHA256摘要40c17132…8c15、8146行（團隊回報）；保留完整版本，勿使用早先截斷版本。
- TinyML_SelfTest_20261225.log、TinyML_Shadow_20261225.log、BoardA_R48_restore_20261225.log；現場回報PASS，原始檔及兩次Arduino Verify輸出待歸檔。
- VIB2錄影由團隊提供；可展示異常→降載→持續異常→停機，不應將正常Replay啟動階段標成已驗收的正常LIVE，也不可剪輯成有低速重新確認的結論。
- Host：A3 v0.2.8 results/v028/；TinyML results/（metrics.json、CV、predictions、c_parity、host_regression、selftest_host、baseline_integrity）；原Demo與候選包均保留原始MANIFEST。
- 重現（無致動）：A3 python3 tools/run_tests.py、check_adapter.py、check_real_pi.py、check_real_h6b.py；TinyML tools/extract.py、train.py、test_model.py、regress.sh。環境及說明見原候選ZIP。
- 課程報告結構依《嵌入式系統設計_期末專題說明》：問題描述、方法工具、系統設計、程式碼及說明、軟硬體整合驗證、結論、附件。

### 凍結交付包 SHA256（本地交付檔案，非 ESP32 實際燒錄映像雜湊）
- `MotorGuard_BoardA_R4.8-candidate_2026-12-25 (1).zip`: `0d10618794f82b804d5a26365e72fe30f46cd4debca45b5fd5e64cc659288e31`
- `MotorGuard_A3_H6b_v0.2.8-CANDIDATE.zip`: `bd07706114ad860f777bdba6879bb47a0c22312edf12965239aee6cc807bc444`
- `MotorGuard_TinyML_v0.1_SHADOW_CANDIDATE.zip`: `048f6b1be04972bb78503d96ce5044b0ffc427fc1126f717488ef1cb4b80895d`
