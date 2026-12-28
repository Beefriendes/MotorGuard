# MotorGuard R4.9-ML / R5.0-Hybrid ｜獨立診斷與融合比較候選（2026-12-25）

**狀態：HOST PASS / ESP32 VERIFY & 無致動 SelfTest PENDING / 控制介入 HOLD。** 原 R4.8、v0.2.8、TinyML v0.1、Demo R4.4 均不修改；本包沒有任一開關可把實驗判定送入 MG/1。不得以 Host PASS 代替實機驗收。以現有資料探索外部振動辨識，非真實馬達故障分類。

## 目錄
- firmware/BoardA_R49_ML：R4.8 TX + 獨立 ML 分類與時序，只在 LIVE 以 USB #ML49 輸出。
- firmware/BoardA_R50_Hybrid：R4.8 TX + 相同 ML + OR 與 Conditional 兩種假設診斷，USB #HY50。
- firmware/BoardA_Comparison_SelfTest：純 USB 403 筆固定特徵向量、無 MPU／MG/1／馬達輸出。
- data/windows.csv：403 列凍結特徵與原始條件，sources.json：來源 SHA256。
- results/：兩方向跨運轉資料與預測、C parity／Host 實測記錄、模型門檻、基準一致性。
- tools/：可重現資料抽取、訓練、C parity、韌體 Host 回歸、v0.2.8 Host 序列路由。
- host_test/：沿用原先 R4.8 Host shim，含原正常 raw bin 及 VIB2 4 個原始 windows 的連續資料循環壓力測試（不是新硬體量測）。
- Comparison_Report.md：比較結果及限制；RUNBOOK_NoActuation.md：待執行的硬體前置步驟。
- SHA256SUMS：此包所有檔案的雜湊，包內不含 Board B 韌體改版。

## 重現
環境：Python 3 + pandas/numpy/scikit-learn 1.8.0、gcc/g++、bash。Python 以 float32 模型輸入對齊 C。前置檔案：原 R4.8 ZIP（解壓的 BoardA_A2_R48 sketch）、v0.2.8 ZIP（解壓根目錄）。不需要硬體。
```bash
# 已附 403 rows；若有原始 ZIP/log，可選擇重抽取
python tools/extract.py /path/to/original/upload
python tools/train_compare.py
python tools/test_parity.py
python tools/generate_selftest.py
bash tools/test_selftest_host.sh
bash tools/regress.sh /path/to/BoardA_A2_R48
python tools/test_boardb_route.py /path/to/MotorGuard_A3_H6b_v0.2.8-CANDIDATE
sha256sum -c SHA256SUMS  # 應在重現前於解壓根目錄核對；重跑會改寫結果檔（時間量測可變）
```
Host 的 Board A mock 事件及 UART TX 必須與原版一致；v0.2.8 真實 sketch 的 Host shim 則只使用離線候選嚴重度序列驗證可能的路徑，不是把 R4.9/R5.0 的線上 TX 接到真實 Board B。
