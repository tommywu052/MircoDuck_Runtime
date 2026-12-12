# 功能與服務對照

| 功能 | 載入條件／服務 | 限制 |
| --- | --- | --- |
| 站姿、行走、頭部、停止 | robotd + webd :18090 + gateway :8097/8443 | 必須保有唯一 motor owner 與正確校正 |
| 基本姿態與踢球／翻滾 | config 中 policy 路徑 | alpha 家族通常 61 維觀測、14 維輸出，啟動時檢查 |
| 前跳 C1 | DUCK1_REPLICA_HOP + DUCK1_REPLICA_HOP_C1 | controller 檢查 SHA-256；站穩後手動觸發 |
| 大踏步 | DUCK1_MARCH_ONNX | 修正版模型，需硬體確認 |
| SOMA R23 | SOMA_BUNDLE | 實驗踏步，抬腳與完整人體步態仍不足；非通用穩定步態保證 |
| 側傾修正倒立（單次） | DUCK1_HEADSTAND_DIR；shell capture ONNX 已內嵌於 Rust crate | 動態動作，有姿態／時間保護；仍需機身支撐與停止機制 |
| 單腳站立 | DUCK1_CATCH_PROFILE、modelApi、telemetry 記錄器 | 右腳支撐／左腳抬高；來源 catch C++ 一併提供 |
| 原地小跳 | DUCK1_VERTICAL_HOP=1 | P15 實驗控制器；預設停用 |
| 麥克風／Duck 播放／相機 | voice app :19543 + ALSA/V4L2/模型 | 手機遠端麥克風需 HTTPS；語音須外部 backend |
| 追紅點與雷射／自主 | mobile_laser、visual_games、voice、NAV :8093 / AUTOD :8096 | 不是僅啟動 gateway 就能使用；需額外感測與自主服務 |

UI 中的可用狀態取決於 robot.modelApi 與上游服務；程式碼存在不代表當前硬體已載入。
本次刪除兩個後段回中單次倒立按鈕，保留底層能力；UI 的側傾修正單次倒立保留。
原始三拍倒立仍放在更多功能。

感測器額外程式包含 ToF geometry、RGBD 與 NOOA adapter；這些屬進階可選整合，
未列為完整新機一鍵安裝。廠商 sensor firmware、外部模型服務、訓練環境及導航地圖不在此發佈。
