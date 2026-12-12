# 安裝與建置

## 1. 環境與原生函式庫

目標為 Radxa Zero 3W / Linux aarch64，OpenMicroDuck Feetech HD1910（15 joints）。
`microduck` / XL330 另有 driver，但不可直接套用 HD1910 設定或零位。

Linux 建置套件：

```bash
sudo apt-get update
sudo apt-get install build-essential pkg-config libasound2-dev libudev-dev libdbus-1-dev libclang-dev
cd controller
cargo build --locked --release -p robotd -p robotctl -p webd -p padd
```

在 ARM64 板端原生建置最直接。交叉編譯需另備 ARM64 sysroot、C/C++ linker 與 ALSA/udev/dbus
目標函式庫；`.cargo/config.toml` 提供 `cargo board` zigbuild alias，但不能代替這些相依套件。
不要把 x86_64 二進位複製到板端。

Rust 的 `ort = 2.0.0-rc.11` 使用動態 ONNX Runtime；原始碼標示最低 1.23、目標 1.28.0。
請安裝符合目標架構的版本，設定 `ORT_DYLIB_PATH`。Python onnxruntime wheel 與 Rust
載入的 `.so` 是不同安裝項目。詳見 [lib](../lib/README.md)。

## 2. 板端配置

以下範例以 checkout 在 `/opt/microduck-runtime` 為前提。
先備份原本 robotd 執行檔、所有 systemd drop-ins、`/etc/robot/robotd.toml` 與校正資料。
新建置不應覆蓋另一台機器的 home、方向、IMU mapping、限位或增益。

坐姿移動與手柄六動作映射的模型載入、按鍵表、`--duck1-actions` 與仲裁 socket 設定，
請見 [功能與服務對照](FEATURES.zh-TW.md)。

將 `config/runtime.env.example` 複製為 `/etc/microduck-runtime.env` 並依實際路徑修改。
將 `config/robotd.example.toml` 作為參考，把 policy 路徑合併到自己的設定，保留個別機器的校正。
`DUCK1_VERTICAL_HOP=0` 預設停用小跳；進階動作也須逐項確認相容性。

檢視原本的 unit：

```bash
systemctl cat robotd
systemctl cat webd
```

確認原本的 driver、socket 權限與設定檔後，再使用
`config/systemd/robotd-runtime.conf.example` 內容建立自己的 drop-in。
webd 須連 `/run/robotd.sock` 並聽 `127.0.0.1:18090`；以 `webd --help` 查看實際參數。
對應指令為 `webd --host 127.0.0.1 --port 18090 --robot-socket /run/robotd.sock`。
不要同時啟動兩個 motor controller。

## 3. 掌上 gateway

在 checkout 建立 Python venv 並安裝根目錄 requirements.txt。
建立與該機器 IP/hostname 相符的 TLS 憑證及私鑰（每台機器自行產生），在手機信任其 CA。
瀏覽器的遠端麥克風需要 HTTPS；本機 localhost 預覽不等同於遠端手機連線。

`config/systemd/duck-mobile.service` 是 unit 範例，預設 user `radxa`、group `robot`。
先確認自己的帳號、socket 存取權及 venv 路徑。一般 HTTP 是 8097，HTTPS 是 8443。

```bash
python tools/radxa_media/mobile_remote.py --port 8097   --cert /etc/duck-mobile/server.crt --key /etc/duck-mobile/server.key
```

UI proxy 僅綁 localhost；板端 gateway 應限於受信任區域網路。
gateway 有 same-origin、獨占 lease、heartbeat/deadman，沒有公開網路的使用者登入服務。

## 4. 影音與雲端語音（選用）

安裝 `requirements-voice.txt`；ARM64 上 openwakeword 的選用 tflite wheel 可能無法安裝時，
可先安裝 requirements-board.txt，再以 `pip install --no-deps openwakeword==0.6.0` 搭配 ONNX。
舊 requirements-board.txt 的 Python ORT 釘選屬歷史環境，Rust `.so` 仍須符合上述版本。

使用 `tools/radxa_media/app.py --help` 查看板端 `--local`、模型目錄與設定選項。
把 `robots.json` 的文件示例 IP `192.0.2.10` 改為自己的位址。
Realtime 模式使用自行建立的 JSON，含 `AZURE_OPENAI_ENDPOINT`、`AZURE_OPENAI_API_KEY`、
`AZURE_OPENAI_DEPLOYMENT_NAME`，透過 `--config-json` 傳入；不要提交金鑰檔。
Hub 模式依 `voice-hub.env.example` 設定，自行部署相容的外部 Hub，本 repo 不提供 Hub server。
語音 HTTP 服務須使用 port 19543，對應 gateway 的 VOICE upstream。

IMX219/V4L2、Rockchip ISP、ALSA codec、wake/VAD 模型及 sound bank 均須在硬體上另行配置；
程式不包含廠商 OS kernel／韌體。對照來源檔內裝置路徑後再啟用影音。

## 5. Flamingo 記錄器

一鍵單腳站立在開始前檢查有效 telemetry 記錄與可寫 trials 目錄。
建立上述 runtime.env 指定目錄並授權給 gateway 帳號後，以相同環境執行：

```bash
python scripts/record_telemetry.py
```

記錄器只訂閱 robot.state，不發送運動命令。請為長期錄製另行設定容量與輪替。
它同時在 localhost:8098 提供 Flamingo 所需的 `/api/state` 記錄器狀態；
可參考 `config/systemd/duck-telemetry.service` 設定常駐。
UI 預覽也使用 8098，但只在開發電腦運行，請勿在板端與記錄器同時占用該 port。
支撐機身後，先確認健康狀態、IMU、modelApi，再逐項測試起立、停止及動作。

## 6. 還原

停止自己建立的 gateway／recorder，移除自己新增的 runtime drop-in，恢復備份的執行檔與設定，
執行 `systemctl daemon-reload` 後重啟原 unit。不要用別台機器的設定覆蓋校正值。
本次整理未修改任何實機服務。
