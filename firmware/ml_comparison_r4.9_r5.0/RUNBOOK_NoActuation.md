# 無致動 ESP32 關卡（待執行；不准上電馬達）

目的：補足 ESP32 Verify、固定向量 C parity 與實際資源數字。這一步不重新跑 H6a/H6b，也不測實體輪轉。
1. 保留原始 Board A R4.8/Board B v0.2.8 Profile7 及 FAULT 證據。馬達電源 OUTPUT OFF 並保持隔離、不 arm、不清除 FAULT。B 不重燒。A 若處 LIVE，依原流程先 a x 停止收集。
2. Arduino IDE 選 ESP32S3 Dev Module、A 的既有 Core/設定，分別開啟 firmware/BoardA_R49_ML/BoardA_R49_ML.ino 與 firmware/BoardA_R50_Hybrid/BoardA_R50_Hybrid.ino，只按 Verify。各自保存完整編譯輸出與 Flash/RAM bytes；不得填預估值，不上傳這兩個候選。
3. 只在 Board A 進行 standalone SelfTest：開啟 firmware/BoardA_Comparison_SelfTest/BoardA_Comparison_SelfTest.ino，Verify，確認 COM4（或現場實際 Board A port）、輸出關閉且不致動後才上傳。獨立 USB 串列 115200 baud，保存啟動輸出。接受唯一條件：COMPARE_SELFTEST,match=403,total=403,elapsed_us=實測值,verdict=PASS,NO_MG1。elapsed_us 包含 Rule gate/model、ML、fusion、行走及測試比較，不是獨立 TinyML 單次推論延遲。若未見完整結果、FAIL 或編譯問題，不評為 PASS。
4. 複核完畢，Board A 恢復凍結 R4.8；以原 USB 500000 baud 記錄 BOOT/profile_sha=0564938dd76f57b6…、mpu=ok、A IDLE；B duty0/output_cmd0/mV0/FAULT256 保留。無致動 replay 回歸如需進行，維持原批准流程與 OUTPUT OFF。
5. 新模型控制介入仍 HOLD；欲擴充資料，需另外批准 Shadow LIVE 採集（新正常／新受控外部振動、刺激起止記錄、同樣限制與逾時），整次運轉留出，先檢查品質與偵測能力。所有未知、過渡、低速（203 rpm）及高風險保護保留既有規則，不允許本試驗的輸出驅動馬達。
