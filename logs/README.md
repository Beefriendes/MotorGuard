# 實機測試 log（2026-12-25）

由 `mg_dual_term.py` 記錄，每行開頭為 PC 時間戳；`A|` 為 Board A、`B|` 為 Board B、`PC|` 為工具訊息。`#O…` 為 OBS 觀測紀錄。部分檔案為從聊天上傳的副本，以 `SHA256SUMS` 為準。

| 檔案 | 內容 | 結果摘要 |
|---|---|---|
| MVP_R48_v027_stage1_20261225.log | R4.8 + v0.2.7 無致動關卡 | Replay 51/51、55/55，靜止 159 窗 0 超標 |
| MVP_R48_v027_run_20261225.log | R4.8 + v0.2.7 REAL PI 運轉 | duty 飽和 600，平均 275.1 rpm；首個 LIVE 窗 PENDING → FAULT 8192 |
| MVP_H6b_LIVE_20261225.log | H6b 初次（v0.2.8 Profile 7），無外部刺激 | 19/24 NORMAL、無 WARNING；NOT_TRIGGERED；24 s FAULT 4097 |
| MVP_H6b_VIB_20261225.log | 手機計時器震動（03:24） | 11.05 s 降載、13.61 s FAULT 256；Demo 影片推測為此次 |
| MVP_H6b_VIB2_20261225.log | 手機震動（03:37，完整版） | 12.37 s 降載、14.90 s FAULT 256 |
| TinyML_SelfTest_20261225.log | TinyML v0.1 獨立 SelfTest | match 113/113，elapsed 6468 µs / 11300 次 |
| TinyML_Shadow_20261225.log | R4.8 + TinyML Shadow 重播 | Normal 51/51（code 4）、Loose 55/55（code 1） |
| BoardA_R48_restore_20261225.log | 燒回 R4.8 | mpu=ok、無 #TML |
| MotorGuard_Comparison_SelfTest_20261225.log | R4.9/R5.0 比較 SelfTest | 403/403 PASS（兩次） |
| MVP_R50_LIVE_NORMAL_20261225.log | R5.0 開機、靜止檢查、Test N 第 1 次 | 開機 mpu=absent（LIVE 後恢復）；Rule OUTER_RULE 誤報 → 降載 → FAULT 256 |
| MVP_R50_LIVE_NORMAL2_20261225.log | Test N 第 2 次（未經核准重跑） | Rule 同軸頻譜 1,1,2,2；TinyML 4/4 NORMAL；Conditional 0,0,2,2 |
| MVP_R50_LIVE_NORMAL3_20261225.log | Test N 第 3 次（未經核准重跑） | 四種方法均判異常（RMS-Z ≈0.47） |

## 已知偏差（照實保留）

- VIB／VIB2 缺少震動前正常 LIVE 基準；VIB 的降載早於鬧鐘響起
- 多次晚停、OUTPUT 延後關閉；Test N 第 1 次電源限流誤設 0.43 A
- R5.0 三次 Test N 的振動特徵（RMS X/Y/Z）每次不同，推測安裝狀態不穩

## 公開版修改說明

公開版已將 log 中 PC 記錄路徑的 Windows 使用者名稱替換為 `USER`（只改 `PC| 開始記錄 … log=C:\Users\…` 這類路徑行），其餘內容未變。因此本資料夾 `SHA256SUMS` 是替換後的雜湊；報告中引用的 SHA256（例如 `ad086712…`、`40c17132…`）是替換前原始檔的雜湊，兩者不會相同。
