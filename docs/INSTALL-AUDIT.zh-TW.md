# 新使用者安裝與完整性檢查 — 2026-12-12

## 結論與實際範圍

已從 GitHub 乾淨 clone、隔離 Python 3.12 環境開始檢查，並修補本輪發現的缺漏。
README 的離線預覽可獨立執行；支援的實機 runtime 原始碼、34 個 ONNX、配套資料、原生函式庫原始碼、
建置流程與服務範例已收錄。語音另需以固定版本／雜湊下載 4 個外部 wake/VAD 模型。

實機仍必須具備相容 OS／驅動、自己的校正與正確 ToF 型號；Azure／Hub 需自己的服務與私有憑證。
因此不能把「來源與離線流程完整」解讀為任何空白 SD 卡或任意機型下載後即可直接運動。
本次測試沒有連到馬達、麥克風、相機或 Azure，也未改動實機服務。

## 分項檢查

| 項目 | 結果與重現方式 |
| --- | --- |
| 乾淨 Python 基礎安裝 | requirements.txt 在獨立 Python 3.12 venv 安裝成功；預覽與本機 proxy --help、HTTP 預覽測試通過 |
| 語音安裝 | 原 requirements-voice 的 openwakeword/TFLite 衝突已修正；install_voice.py 可安裝並檢查 ONNX imports |
| 喚醒／VAD | 固定 v0.5.1 的 4 個模型下載、SHA-256 核對、Detector 初始化與 reset 通過 |
| 機器人 ONNX | check_models.py 對 34 個收錄檔案逐一建立 CPU session，以合成輸入推論，輸出無 NaN／Inf |
| Rust 主程式 | Linux release 建置 robotd、robotctl、webd、padd、sounds、tofd 通過 |
| 原生輔助程式 | C 相機擷取、VL53L5CX counts `.so`、laser、official core、autod brain、nav core 均建置通過 |
| 聲庫 | sounds ensure-bank 在隔離目錄以固定 seed 產生完整 WAV，未播放音訊 |
| 完整策略載入 | FakeIo robotd 載入基礎策略與 9 組進階能力；含前跳 C1/C7、倒立、march、tumble、坐姿與 Flamingo |
| 原生 Web／IPC | release webd 的 HTTP 靜態頁面與 WebSocket → FakeIo robotd 的 robot.health 回覆通過 |
| Python 服務入口 | app.py、board_voice_agent.py、autod service、leg_navigation 的 --help 在乾淨語音環境通過 |
| 自動測試 | 原生 Linux 來源副本：Python 49 項、Rust 337 項通過；未放寬任何實機 watchdog 時限 |
| 靜態資源 | Cargo path dependencies、Rust include_str/include_bytes、必要 ONNX／reference、文件連結與設定路徑檢查通過 |
| 憑證隔離 | Azure 範例 key 為空；API 回覆不含 key；私有設定與 TLS key 不放 repo |
| 獨立金鑰掃描 | Gitleaks 8.30.1 官方套件核對 checksum；工作樹與全部 Git 歷史以 redact=100 掃描，未發現疑似洩漏 |

Gitleaks 是靜態偵測，結果不是「任何格式的秘密都絕不可能存在」的保證；另已檢視 literal credential
assignments、設定範例、模型來源與新增檔案。實際 Azure 私有設定沒有被複製到此 repo。

## 這次修正的安裝缺口

1. Python 3.12 無 TFLite wheel，導致 openwakeword 的一般依賴安裝失敗；改為明確 ONNX-only 安裝腳本。
2. 補上可核對 SHA-256 的 wake/VAD 準備腳本與 C API `.so` 查找工具。
3. 補回辨識重試提示音 asr_retry.wav，並以目前 checkout／可設定遠端目錄解析相機與語音輔助程式。
4. 補齊統一路徑的仲裁、padd、webd、語音、自主／導航 unit 範例，保留原有 robotd 校正及單一馬達 owner。
5. 補回 official_core 原始碼、幾何資料及導航 r7 保存來源；新增原生 helper 建置腳本。
6. FakeIo 載入測試發現通用範例增益與進階 actor 的 P6 要求不符；範例明確改為 HD1910 P6 配套並說明相容性，未修改實機增益。
7. 檢查器加入缺失資源、文件連結與環境模型路徑檢查，支援沒有 .git 的 ZIP 下載。
8. README 只保留可點擊縮圖，完整手柄圖放在 Features 的六動作映射段落。
9. 補回 mapd 附屬 params crate 測試所需的固定上游設定檔；移除只作 source excerpt 的 odometry 目錄內無法獨立建置的孤立 Cargo manifest。
10. 明確列出掌上 gateway 對語音／自主／導航待命 HTTP 端點的相依；未設定完整上游時，另提供不需 Azure 的原生 webd 基本控制入口，沒有放寬失聯時拒絕接管的門控。

語音 ONNX-only 安裝刻意略過未使用的 TFLite；上游 openwakeword 套件 metadata 因此可能讓通用 pip check
回報缺少 TFLite，但 Detector 的 ONNX 初始化已實際通過。來源與測試在原生 Linux 目錄執行；
OneDrive 的 Windows 掛載目錄曾造成時限敏感的整合測試受檔案 I/O／debug 開銷影響，移到乾淨原生目錄後通過，未修改馬達時限。

## 功能依賴清單

| 功能 | 已提供 | 必須另備／完成 |
| --- | --- | --- |
| 行走、頭部、身體、坐下／站起、踢球、前翻、撿拾 | robotd、webd、UI、repaired/base actors、設定範例 | 相容 HD1910／IMU、每機校正、ORT C API |
| 坐姿移動 | seated 3 actors、cycles、controller、雜湊檢查 | 原坐下策略相容、啟用 DUCK1_SEATED_TRIAL |
| 大踏步、SOMA、側翻、前跳、倒立 | 各 ONNX／reference、內嵌 capture、環境範例 | 對應硬體／P6 條件、逐項實機驗證 |
| 單腳站立 | native catch C++、精確 R8.3 actors、recorder | 記錄目錄權限與持續更新的 telemetry |
| 六動作手柄 | padd 手勢／狀態／IPC、unit、按鍵圖 | 配對、input 權限、--duck1-actions、共享仲裁 |
| 叫聲、長音、Duck 同步播放 | sounds 合成器、WAV／DSP／ALSA adapter | 產生板端聲庫、有效 codec／喇叭 |
| 對話／按需看圖／手機通話 | Azure 與 Hub clients、手機音訊、ONNX wake/VAD 準備流程 | 自己的 backend、網路、私有 key、ALSA、手機信任 HTTPS |
| 相機與追紅點 | Python frame owner、C 擷取、Rust laser core | IMX219／ISP／V4L2、編譯 helper、相容 ToF／校正 |
| 避障、自主、地圖導航 | arbiter、ToF/source、mapd/maploc、official core、brain、nav core | 相容 sensor、單一 tofd、地面／定位校正與自己的地圖 |
| 原地小跳 | P15 常數／kernel 與啟用開關 | 預設關閉，須自行實機資格確認 |

### 保存程式不代表所有研究入口都已驗證

導航 r7 核心來自本機保存的 2026-11-14 source snapshot，已確認可建置與 JSONL 協定，
不宣稱它等於使用者目前板端所有後續客製版本。原生 laser 也是既有保存來源重建，來源說明保留於該目錄。
額外通用視覺遊戲所引用的 duck-games 不在本次支援的追紅點流程，未提供其原生原始碼；
NOOA、Isaac 模擬、額外訓練／研究入口與外部 Hub server 不列入 README 的直接安裝保證。
若要使用這些額外入口，需要其獨立上游／外部環境，不能把它們當作已通過本次實機測試。

## 尚需實機確認

ARM64 本機／交叉建置、板端群組／裝置權限、相機與音訊驅動、實際網路／Azure 認證、
手柄配對與按鍵行為，以及每項動作的停止／失聯／負載行為，都須在目標機器上確認。
下載者應依安裝文件逐層驗證，不以本機 FakeIo 結果取代硬體測試。
