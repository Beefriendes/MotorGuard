# 測試結果圖

圖中數值全部取自 `logs/2026-12-25/` 的實機 log 與 `firmware/ml_comparison_r4.9_r5.0/data/windows.csv`，沒有模擬或補點。重新產生：

```
pip install matplotlib pandas numpy
python docs/figures/make_figures.py . docs/figures
```

| 圖 | 內容 | 資料來源 |
|---|---|---|
| `01_pi_speed_control.png` | PI 轉速控制：正常運轉 24 s 試運轉的轉速與 PWM | `MVP_H6b_LIVE_20261225.log` |
| `02_derate_test.png` | 減速（降載）測試：手機鬧鐘震動 → 診斷警告 → 降速 → 保護停機 | `MVP_H6b_VIB2_20261225.log` |
| `03_triaxial_sensor_test.png` | 三軸感測器測試：280 rpm 正常運轉與手機震動的 X／Y／Z 振動比較 | `windows.csv` |
| `04_board_a_timing.png` | Board A 即時性：每個分析窗的處理時間 | H6b LIVE、VIB、VIB2 三份 log |
