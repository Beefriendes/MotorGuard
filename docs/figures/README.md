# 測試結果圖

圖中數值全部取自 `logs/2026-12-25/` 的實機 log 與 `firmware/ml_comparison_r4.9_r5.0/data/windows.csv`，沒有模擬或補點。

## 1. PI 轉速控制

正常運轉一次完整的 24 s 試運轉。啟動後約 1.5 s 升到 270 rpm 以上，之後穩定在目標 279.7 rpm 附近；時間到自動停機。

![PI 轉速控制](01_pi_speed_control.png)

資料：`MVP_H6b_LIVE_20261225.log`

## 2. 減速（降載）測試

手機鬧鐘震動使 Z 軸振動升高 → Board A 判定警告 → Board B 降速到約 203 rpm → 異常持續，保護停機。

![減速測試](02_derate_test.png)

資料：`MVP_H6b_VIB2_20261225.log`

## 3. 三軸感測器測試

同樣 280 rpm 下，比較正常運轉（281 窗）與手機震動（8 窗）的 X／Y／Z 振動。Z 軸差異最明顯。

![三軸感測器測試](03_triaxial_sensor_test.png)

資料：`windows.csv`

## 4. Board A 即時性

運轉時段 42 筆的中位數 95.2 ms（三份 Log 全部 754 筆為 94.6 ms），只占每窗可用時間（約 511 ms）的 1/5。

![Board A 即時性](04_board_a_timing.png)

資料：`MVP_H6b_LIVE`、`MVP_H6b_VIB`、`MVP_H6b_VIB2` 三份 log

## 重新產生

```
pip install matplotlib pandas numpy
python docs/figures/make_figures.py . docs/figures
```
