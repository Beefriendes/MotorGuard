# MotorGuard TinyML MVP v0.1 — 正式報告補充（2026-12-25）
**現況：模型開發與 Host 驗證完成；ESP32 Verify、板端推論待驗；尚非正式診斷模型。**
本節可取代原正式報告「TinyML 完全未開發」的敘述；R35e-Y1y 仍是唯一正式診斷來源，H6a 未達標、H6b 實機待驗的結論不變。

## 1. 目的與 MIAT 2.0 方法
使用既有振動資料證明可在 ESP32 上執行精簡機器學習推論。採需求定義、FBD 增設獨立 Shadow block、資料品質/工作點 gate、C 模型合成、Host 比較驗證、ESP32 無致動驗收。原始 GRAFCET、Controller、MG/1、R35e-Y1y、PI 與本地保護全部保留。TinyML 結果僅寫 USB log，不映射 severity，不傳至 Board B。

## 2. Dataset 與切分
從 A1 12/20 Handoff 取 900‰ 實測資料；依資料夾判定 normal/loose，避免 loose 原檔名 normal 的標記錯誤。每一個完整視窗由 512 筆 XYZ 資料及對齊 context 形成。m/s² CSV 還原最近 MPU int16 量化值，再用凍結 R4.8 C 程式計算 19 項特徵。模型訓練使用其中 18 項振動特徵，排除電流以降低採集配置混淆。舊 R35d 900‰ 錨點 436.57 ±5 rpm，RPM spread ≤5%，fs 950–1050 Hz（舊 loose r3 的紀錄為 967.647 Hz，可能有採樣率估計差異），q=3，遙測數≥8，gap≤150ms。現行 H6 工作點不在模型域內。

| 資料群 | 運轉 ID | 可用窗 |
|---|---|---:|
| Train normal | normal r1/r2/r4 | 58+58+58=174 |
| Train loose | loose r2/r4 | 58+47=105 |
| Holdout normal | normal r3 | 58 |
| Holdout loose | loose r3 | 55 |
| 合計 | 7 次運轉 | 392 |

剔除 loose r4 w27–37 共11窗（含已確認 w29–36 與待確認鄰近窗，保守排除、不更動原資料）、1 品質不合格窗、7 無 context 的尾窗。標籤是運轉級別，不是逐窗獨立確認的故障 ground truth。以整次運轉而非隨機窗切分，holdout 未用於調參。7 次皆為同一舊採集流程，並非跨硬體、不同日期、不同故障樣本的泛化驗證。loose r3 先前也是 Demo replay 來源，故獨立性僅指不參與 TinyML 訓練。

## 3. 模型
DecisionTreeClassifier，depth 1–4、min_samples_leaf 5/10，訓練組分成兩組跨運轉交叉驗證（各含 normal/loose），依平均 balanced accuracy、最差 fold、最簡深度、較大 leaf 選擇。各類總權重相同，同一類各運轉總權重相同。最後選出 depth=1、min_samples_leaf=10；3 nodes／2 leaves：
- RMS_X ≤ 0.044286889955401421 m/s² → NORMAL；
- RMS_X 大於該值 → LOOSE。
這是一棵由資料學得閾值的決策樹（decision stump），不是手動設定的正式保護門檻。C 推論只需一次比較、無 heap、無 TFLite runtime；Host x86 編譯 model object text + rodata 合計 82 bytes（依工具鏈而異，不是 ESP32 Flash 實測大小）。需實際測 ESP32 Flash、RAM、推論延遲。

## 4. 驗證結果
| 指標 | 結果 | 解讀 |
|---|---:|---|
| 訓練組 accuracy | 242/279=86.74% | TN141 FP33 FN4 TP101 |
| 2-fold train group CV balanced accuracy | 平均87.07%，fold 74.14% / 100% | 運轉間變動明顯 |
| Holdout normal | 58/58 | FP=0（該單次運轉） |
| Holdout loose | 55/55 | FN=0（該單次運轉） |
| Holdout window accuracy | 113/113=100% | TN58 FP0 FN0 TP55；不是 LIVE accuracy |
| Python / C 推論一致性 | 392/392 | 含訓練與留出，位元等效 float32 比較 |
| Gate tests (品質、RPM、狀態、特徵) | 14/14 | 279.66 / 203.58 rpm 主動 abstain |
| Standalone 測試向量 Host | 113/113 | 同一份 C 模型與板端向量 |
| R4.8 原始非 ino 檔案 | 30/30 SHA256 同一 | 主模型/MG1/MPU 不變 |
| 整合 Host regression | 8/8 | B events、診斷 TX 完全一致，正常/異常、固定 RPM、USB 57600/19200、Replay |
| 原正式 Replay | normal 51/51，loose 55/55，diff=0 | 正式模型回歸，不應和 TinyML accuracy 混淆 |
| Shadow replay | 55/55 LOOSE；正常600 replay 全 abstain | 舊工作點，非新的實機故障驗證 |
| ESP32 Verify／無致動 SelfTest | PENDING | 下一步 |

Holdout 的 113 個相鄰視窗並非 113 個獨立樣本；100% 只能描述這兩次錄製。訓練組正常窗有33次誤判，跨運轉 CV 最差 fold 74.14%，證據不足以將模型接入保護鏈；目前 209/287 及 HW-1224 203.58/279.66 rpm 沒有可靠標記的異常組。模型對新工況、其他故障、靈敏度與誤報率均未正式驗收。當前安全上限 350 rpm 低於舊 436 rpm，不再實機升速採集舊域。TinyML 僅作功能可行性 MVP，日後新增合規的低速真實故障資料、跨次驗證才可評估正式整合。

## 5. 與 H6b 並行
目前版本保持 Board A R4.8 / Board B v0.2.8 H6b candidate（實機結果仍待回報）；既有安全限制及測試 Runbook 不變。TinyML 用獨立 sketch、離線資料與 Host 進行，不需重跑 H6a、不需轉馬達。下一步先對獨立 TinyML_SelfTest 做 ESP32 Verify＋USB 無致動推論；唯在有備用板或 H6b 完成後才使用原 Board A。測試成功僅代表此模型在 ESP32 執行正確，不代表正式 LIVE 故障診斷已通過。
