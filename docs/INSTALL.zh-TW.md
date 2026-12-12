# 安裝與建置

## 0. 選擇安裝範圍

- **電腦離線預覽**：Windows／Linux／macOS，Python 3.11 或 3.12；照 README 的 venv、requirements.txt、preview_ui.py 即可，不連機器、不需要 key。
- **相容實機 runtime**：Radxa Zero 3W、Linux aarch64、OpenMicroDuck HD1910，需先有廠商支援的 OS、串口／IMU／相機／音訊驅動、舵機校正，以及原本可用的 robotd 服務。
- **額外導航／自主**：再加相容 ToF、mapd、定位／地面校正與本文件的輔助核心。開機只待命，功能須手動開始。

本 repo 是 runtime 原始碼，無法從空白 SD 卡取代廠商 OS 與個別硬體校正。
本次乾淨環境測試為 Linux x86_64 / Python 3.12，另以 FakeIo 驗證服務與策略載入；
未將這些結果當成新的 ARM64 實機資格確認。詳細範圍見 [檢查報告](INSTALL-AUDIT.zh-TW.md)。

## 1. 建立板端工作目錄與 Python 環境

以下路徑以 `/opt/microduck-runtime` 為前提。改位置時，也要修改環境檔與 unit。
先確認 Python 是 3.11 或 3.12，Rust/Cargo 至少 1.89，C++ 編譯器支援 C++17。

```bash
sudo apt-get update
sudo apt-get install git python3-venv python3-dev build-essential pkg-config \
  libasound2-dev libudev-dev libdbus-1-dev libclang-dev openssl alsa-utils v4l-utils
sudo install -d -o "$(id -un)" -g "$(id -gn)" /opt/microduck-runtime
git clone https://github.com/tommywu052/MircoDuck_Runtime.git /opt/microduck-runtime
cd /opt/microduck-runtime
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python scripts/validate_release.py
```

Rust 請依自己的發行版／工具鏈安裝方式準備，並讓 cargo 出現在 PATH。
後續 Bash 指令均由 repo 根目錄執行。電腦預覽不需要 apt、Rust 或 `/opt` 安裝。

## 2. 影音套件、喚醒模型與 ONNX Runtime

```bash
python scripts/install_voice.py
python scripts/prepare_voice_models.py models
python scripts/check_models.py
python scripts/find_onnxruntime.py
python tools/radxa_media/app.py --help
```

安裝腳本先安裝 requirements-voice.txt，再以 `--no-deps` 安裝 openwakeword 0.6.0。
它刻意採 ONNX，避開上游在 Python 3.12 強制要求但沒有相容 wheel 的 TFLite 相依；所需 ONNX 相依已另列。
不要把歷史 `tools/radxa_media/requirements-board.txt` 當成新安裝流程。

4 個喚醒／VAD 模型由 openWakeWord 固定 v0.5.1 release 下載，逐檔核對內建 SHA-256，
執行時不會自動下載。外部模型授權依 [openWakeWord](https://github.com/dscripka/openWakeWord#license) 與各模型上游條款；
機器人的 34 個動作／支援 ONNX 已收錄在 repo。

Rust 的 ort 動態載入原生 ONNX Runtime C API，最低版本 1.23，來源工作區目標版本 1.28.0。
find_onnxruntime.py 會從 Python wheel 找到可載入且具有 OrtGetApiBase 的函式庫。
將印出的**實際絕對路徑**填入稍後環境檔的 ORT_DYLIB_PATH。
本次乾淨環境 wheel 為 1.32.0，已驗證可由 Rust controller 載入全部策略。
若目標平台 wheel 未附 C API `.so`，需安裝該架構的官方 ONNX Runtime build，不可混用 x86_64 與 ARM64。
僅使用馬達策略、不需要影音時，可只安裝 `onnxruntime>=1.23,<2` 後查詢函式庫。

## 3. 建置控制器與原生輔助程式

```bash
cd controller
cargo build --locked --release -p robotd -p robotctl -p webd -p padd -p sounds -p tof
cd ..
bash scripts/build_native_helpers.sh
```

第一個指令產生 controller/target/release 下的控制器、手柄、webd、sounds 及 tofd。
輔助腳本只建置、不安裝或啟動服務，輸出至 build/native：

| 輸出 | 用途 |
| --- | --- |
| capture_rgb_stream | 帶時間戳相機擷取；否則可回退 v4l2-ctl |
| libtof_counts.so | VL53L5CX counts driver；不是通用 L7/L8 驅動替代品 |
| duck-laser-native | 紅點追蹤核心 |
| duck-official-core | 固定上游的避障／地圖幾何核心 |
| duck-autod-brain | 自主狀態機 |
| duck-nav-core | 保存的 navigation-r7 JSONL 目標控制核心 |

原生建置最直接。交叉編譯另需目標 sysroot、C/C++ linker 及目標函式庫；cargo board alias
不能取代這些資源。預設輸出均屬**執行建置的主機架構**。

在 Linux 執行無硬體測試，確認模型、native web 與 IPC；它只會使用 --fake：

```bash
python scripts/smoke_fake_stack.py
```

## 4. 保留校正並合併設定

先備份現有 robotd、/etc/robot/robotd.toml、所有 systemd drop-ins、舵機零位、方向、限位、IMU mapping、增益、pairing 與網路設定。
不要覆寫舊機器設定；先看 `systemctl cat robotd padd webd`。

```bash
sudo groupadd -f robot
sudo usermod -aG robot radxa
sudo install -d -m 750 -o root -g robot /etc/robot
sudo cp -n config/runtime.env.example /etc/microduck-runtime.env
sudo chmod 640 /etc/microduck-runtime.env
```

範例 unit 的帳號為 radxa／群組 robot；若 OS 帳號不同，請修改 unit，並確認 input、串口、音訊與 I²C 權限。
將 policy 路徑及設定從 config/robotd.example.toml **合併**到自己的設定；新機必須先完成自己的校正。
範例 policy.gain=6 是公開進階策略的 HD1910 P6 配套，不是全機型預設。
保留不同增益的機器時，不要啟用要求 P6 的倒立／小跳等策略，否則載入會拒絕並回報 policy unavailable。
SOMA reference/home 也是訓練策略契約，不是別台機器可直接使用的校正。

編輯 /etc/microduck-runtime.env：修正 ORT_DYLIB_PATH；按需求啟用已有模型的動作。
坐姿移動 DUCK1_SEATED_TRIAL 預設註解，小跳 DUCK1_VERTICAL_HOP 預設 0。
[Features](FEATURES.zh-TW.md) 列出坐姿交接與手柄完整按鍵。

## 5. 聲庫、相機與 ToF

```bash
sudo controller/target/release/sounds ensure-bank --dir /var/lib/robot/sounds
sudo install -d /usr/local/lib/microduck-camera
sudo install -m 755 build/native/capture_rgb_stream /usr/local/lib/microduck-camera/capture_rgb_stream
```

sounds 只產生 WAV，不會播放或移動；音訊需可用的 plughw:aic3104 ALSA codec。
相機需 IMX219／V4L2 與相容 Rockchip ISP。camera_prepare.sh 保存了特定板子 media graph 設定，
若確定接線／節點一致，才安裝為 /usr/local/sbin/radxa-camera-prepare 並採用相應 unit。
它會停啟 ISP／舊 mediad；勿在 media graph 不同的板子直接執行。

已有相容 tofd 時保留它。Rust tofd 原始碼含 L5/L8 支援；counts 版 Python helper 與 `.so` 是另一部署選項。
採後者時才安裝 `.so` 到 /usr/local/lib/microduck-tof/libtof_counts.so，並用 board_tof_counts.py --help 設定。
**同一 ToF 只能有一個 bus owner**，兩者不可同時啟動。L7／其他板的驅動、韌體與地面校正須另備。
導航／避障／追紅點須新鮮相容的 /run/tofd/tof.sock 資料；沒有感測器時，軟體啟動不等於功能已可用。

## 6. 私有 Azure 設定與手機 HTTPS

依 [Azure 文件](AZURE.zh-TW.md) 建立 /etc/robot/voice-config.json，權限 600，填入自己的 endpoint、key、deployment 與 voice。
服務以 --config-json 載入，檔案放在 repo 外，公開範例 key 留空。
Hub 需自行部署外部服務，參考 voice-hub.env.example；修改 unit 的固定 Realtime／config-json 參數為 --voice-backend hub。

手機麥克風需要 HTTPS。每台自行產生憑證／私鑰，存放 repo 外；YOUR_DUCK_IP 須換成實際位址：

```bash
sudo install -d -m 750 -o root -g robot /etc/duck-mobile
sudo openssl req -x509 -nodes -newkey rsa:3072 -days 365 \
  -subj /CN=microduck.local -addext 'subjectAltName=DNS:microduck.local,IP:YOUR_DUCK_IP' \
  -keyout /etc/duck-mobile/server.key -out /etc/duck-mobile/server.crt
sudo chown root:robot /etc/duck-mobile/server.key
sudo chmod 640 /etc/duck-mobile/server.key
sudo cp /etc/duck-mobile/server.crt /etc/duck-mobile/duck-mobile-ca.crt
```

手機信任憑證後，連線 https://YOUR_DUCK_IP:8443/ 。勿用此命令覆蓋已有的有效憑證。

## 7. 安裝服務範例，逐層確認

config/systemd 是本次統一路徑的新範例；tools/radxa_media 的 unit 是舊部署參考，不可混用。
先確認帳號、權限、裝置、絕對路徑及舊 drop-ins，再安裝需要的 unit；勿批次覆蓋現有服務。

| 服務 | 執行／連線 |
| --- | --- |
| 原有 robotd + robotd-runtime.conf.example | 新 robotd 讀自己的 /etc/robot/robotd.toml；socket /run/robotd.sock |
| radxa-voice-agent | 唯一共享仲裁；/run/radxa-voice/{robot,control,autod}.sock |
| webd | localhost:18090，接仲裁 robot.sock |
| padd | 接仲裁 robot.sock；只讀 robotd 狀態；含 --duck1-actions |
| radxa-conversation | localhost:19543，板端 ALSA／相機／語音 |
| duck-telemetry | localhost:8098，robot.subscribe 記錄與 Flamingo 狀態 |
| duck-mobile | HTTP :8097／HTTPS :8443，UI 與獨占 lease |
| duck-autod | localhost:8096，待命端點供 gateway 確認控制狀態；啟動自主動作另需 ToF、幾何核心及 brain |
| duck-navigation-ui | localhost:8093，待命端點供 gateway 確認控制狀態；執行路徑另需 ToF、mapd 與導航核心 |

Flamingo 開始前會檢查記錄目錄，先建立並授權：

```bash
sudo install -d -m 750 -o radxa -g robot /var/lib/microduck-runtime/telemetry /var/lib/microduck-runtime/trials
```

將選用 unit 複製到 /etc/systemd/system，按既有 unit 加入 robotd drop-in 後執行 sudo systemctl daemon-reload。
先啟動 robotd、仲裁與 webd，查看日誌及 robot.health/modelApi；再啟動手柄、記錄器、語音、gateway。
每步以 systemctl status／journalctl -u 確認，避免兩個 motor controller 或兩個 sensor owner。
最後支撐機身，手動驗證起立、停止、卸力、失聯停止，再逐項測動作。

完整掌上 gateway 的接管／動作門控會同時讀取語音、自主及導航狀態：即使不啟動自主／導航動作，
它們的待命 HTTP 服務仍須可用。服務失聯時會拒絕接管，不把「讀不到」當作「沒有控制者」。
請先確認 localhost:19543/voice/camera/status、localhost:8096/api/state、localhost:8093/api/state 都能回應，
再使用掌上接管。這些狀態服務的存在不等於 ToF／定位已就緒；實際功能仍受各自就緒檢查限制。

若目前只要基本控制，不裝雲端語音，可先啟動 robotd、radxa-voice-agent 與 webd，
由自己的電腦建立 `ssh -L 18090:127.0.0.1:18090 radxa@YOUR_DUCK_IP`，
瀏覽 http://127.0.0.1:18090/ 使用原生控制台。這條路徑不經掌上 gateway 的 HTTP 狀態檢查，也不需 Azure key，
但仍經同一個板端仲裁與 robotd；不要同時開其他控制者。

服務只在受信任 LAN 使用；same-origin／lease 不是 Internet 登入驗證。
mobile_local.py 是本機 UI proxy，不會替機器安裝上游服務。

## 8. 還原

停用自己新增的服務，還原備份的程式、設定與修改的 drop-in，daemon-reload 後重啟原服務。
不要覆寫其他機器的校正或 pairing。本次 repo 檢查未修改任何實機服務。
