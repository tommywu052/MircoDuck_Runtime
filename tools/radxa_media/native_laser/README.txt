一號機紅點辨識：純 Rust 修正版 v2 — 2026-12-04

狀態：已完成離線驗證及 ARM64 編譯，準備部署；尚未更新實機。
此方案取代前一版 OpenCV 補強方案。

執行架構
相機原始 640x360 UYVY -> 單一 Rust 雷射核心 -> 原本的 Python 控制門控。
Rust 原有亮紅點判斷仍然保留；沒找到時才執行暗小紅點分支：
紅色色度方向、連通區域、大小與形狀、四側局部對比、連續兩幀確認。
新分支直接輸出相機座標與方向，不改寫影像，不做 RGB 轉換，
不呼叫 OpenCV、不新增 Python 逐像素處理、不多啟動一個處理程序。
支撐遮罩與搜尋堆疊會重用。模型不是深度學習，沒有 GPU/NPU 需求。

來源與相容性
實機整合版的完整原始碼未出現在已保存的程式樹或實機備份中。
因此以固定 Pollen 來源 094d4bb4af31ec181156e1ea772437fdd7a55978
的辨識、幾何、追蹤核心重建既有協定，再加入暗點辨識。
詳見 NOTICE.txt、LICENSE、native-source.zip 與 validation.json。
這是有對照驗證的原生核心重建，不應描述為已取回原整合版的所有原始碼。

已通過
- 6 項 Rust 測試，涵蓋小暗紅點、反光、大片紅物、橘色／紫色物、
  零碎紅邊、雜訊、歧義、失去目標與時間中斷後重新確認。
- 7 張紅點圖片由原版 0/7，改善為 7/7；4 張無紅點圖片維持 0/4。
- 128 組基準案例，原實機執行檔、重建的舊判斷路徑、ARM64 版本，
  在辨識、座標、幾何投影、頭部角度、速度輸出等欄位一致；計時欄位除外。
- 目標記憶、逾時清除、明確重設目標的輸出與舊版相符。
- ARM64 舊圖片連續回放、近距離停止、實際追蹤流程的假控制連線測試通過。
  未提供新鮮 ToF 時，看到紅點也會送零移動；沒有連接或驅動實機馬達。

效能與限制
同一電腦的辨識部分，Rust 版約 0.32 ms，中位數；先前 OpenCV 方案約 1.35 ms。
精確數字與樣本數以 validation.json 為準；這不是 Duck 本機 CPU 或溫度量測。
沒有額外影像副本與 OpenCV 階段，但新判斷本身仍有成本，不能宣稱零額外負載。
ARM64 已在 QEMU 執行；真實感測器畫面、板端延遲、溫度與行走仍需實機驗證。
圖片由壓縮 JPEG 轉回 UYVY，且樣本來自相近場景，不能代表一般準確率。
128 組一致不是所有輸入的形式化證明，重建核心仍應保留實機驗證。

部署內容
- 新增 duck-laser-native（ARM64 靜態執行檔）。
- visual_games.py：追紅點改選新原生核心，紀錄 detector 診斷欄位。
- 原 duck-games 保留給追球；相機顯示、控制權、手動接管、ToF、
  影格有效期及 120 秒工作階段限制沿用原本流程。
- 不部署 laser_visibility.py；目前實機仍是舊版，尚未執行此更新。

在專案根目錄重新驗證與封裝
cargo test --locked --manifest-path tools/radxa_media/native_laser/Cargo.toml
python tools/radxa_media/validate_native_laser.py
python tools/radxa_media/deploy_native_laser.py

後續收到部署指示、實機上線且停止語音／追蹤／導航／巡航／手動動作後，
以 RADXA_PASSWORD 環境變數提供登入密碼，再執行：
python tools/radxa_media/deploy_native_laser.py --apply
預設不帶 --apply 只在電腦準備部署包，完全不連實機。

安裝程式限制一號機 MAC、release、原程式與原核心校驗值。
先在板上用舊影像檢查新原生執行檔，通過後才備份、替換並重啟語音服務。
不重啟 robotd，不自行開啟追蹤或行走。部署失敗自動回復。
備份位於 /var/backups/duck1-laser-rust-<時間>-<識別碼>。
