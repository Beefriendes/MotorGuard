# Demo 影片

- Demo 影片：https://youtu.be/14h_Qk_7Thc
- 三軸振動疊圖版：<!-- YouTube 網址 --> https://youtu.be/________

影片檔不放在 repo 內（體積大）。

疊圖版左上角的曲線由 `overlay_render.py` 產生：數值取自 `logs/2026-12-25/MVP_H6b_VIB_20261225.log`（依影片中馬達啟動與鬧鐘聲判定為同次試驗），以馬達啟動（影片約 8.7 s）對齊，誤差約 ±0.3 s。Board A 在切 LIVE（約 8.8 s）之前為 Replay 輔助啟動，沒有實測振動資料，所以曲線從第一個 LIVE 窗（9.46 s）開始。

重新產生（需要 `pip install cairocffi`、ffmpeg 與 Noto Sans CJK TC 字型）：
```
cd demo
python overlay_render.py
ffmpeg -i 原始影片.mp4 -framerate 30 -i ov/%04d.png -filter_complex "[0:v][1:v]overlay=20:20:shortest=1" -c:a copy 疊圖版.mp4
```
