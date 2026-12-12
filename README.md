# MicroDuck Runtime

OpenMicroDuck 的控制器 UI、Rust robot controller、動作 policies 與影音整合程式。
GitHub repo 名稱沿用 `MircoDuck_Runtime`；專案名稱為 MicroDuck Runtime。

此版本整理自 2026-12-12 本機保存的 Duck 1 P15 controller 原始碼，以及 2026-12-11
shell-capture / Flamingo 掌上 UI。

## 功能與範圍

| 功能 | 對應實作 |
| --- | --- |
| 雙搖桿前後、側移、轉向、頭部控制；站立與停止 | `tools/radxa_media/assets/mobile.*`、`mobile_remote.py`、`controller/webd` |
| 原地大踏步、SOMA R23、坐下／站起、撿拾、左右踢、翻滾、側翻、前跳 C1 | `controller/robotd`、`controller/duck-control`、`policies/` |
| 坐姿移動（stick_follow）：坐著前進、後退、左右側移、斜移與轉向 | `controller/robotd/src/seated_trial.rs`、`policies/seated/`；坐穩後以搖桿控制，放開收腿 |
| 手柄六動作快捷映射 | `controller/padd` 的 `--duck1-actions`：LB 大踏步、RB 前跳 C1、LB+RB SOMA、A 雙擊單腳站立、十字上倒立、X 雙擊側翻；[完整按鍵與啟用方式](docs/FEATURES.zh-TW.md#手柄六動作快捷映射) |
| 側傾修正倒立（單次） | `headstand_capture`；快捷列僅保留此單次倒立鈕 |
| 單腳站立 | Flamingo 右腳支撐／左腳抬高，含能力雜湊檢查與記錄工具 |
| 原地小跳 | P15 原始碼內建；範例環境預設關閉，需自行進行實機資格確認 |
| 鏡頭、手機麥克風、Duck 同步播放、張嘴長音、叫聲 | Python media / voice adapters；需 ALSA、相機及語音服務設定 |
| 追紅點、額外導航／自主模式 | 保留 adapter 原始碼；依賴額外感測器與部署服務，見功能文件 |


## 手柄操作圖

以下為新版六動作配置（需啟用 `padd --duck1-actions`），包含坐姿移動、頭部／身體模式、語音與避障切換。
未啟用新版配置時，部分按鍵仍使用舊映射；[完整按鍵與啟用條件](docs/FEATURES.zh-TW.md#手柄六動作快捷映射)。

![飛智沙漠狐 × MicroDuck 新版手柄操作指南：六動作快捷鍵、坐姿移動、頭部與身體姿態、語音及避障切換](assets/guides/flydigi-microduck-gamepad-20261212.png)

[開啟原尺寸操作圖](assets/guides/flydigi-microduck-gamepad-20261212.png)

## 快速開始

Python 3.11+；motor controller 建置環境為 Linux、Rust 1.89+、C++17。

```bash
git clone https://github.com/tommywu052/MircoDuck_Runtime.git
cd MircoDuck_Runtime
python -m venv .venv
# Linux: source .venv/bin/activate
# Windows PowerShell: .venv/Scripts/Activate.ps1
python -m pip install -r requirements.txt
python scripts/validate_release.py
python scripts/preview_ui.py
```

預覽頁預設為 `http://127.0.0.1:8098/`，僅供檢查 UI，不連接馬達或雲端。
連到已部署 gateway 的機器：

```bash
python tools/radxa_media/mobile_local.py --duck YOUR_DUCK_IP --duck-port 8097 --port 8097
```

這個指令是本機 UI proxy，Duck 必須已運行相容的 gateway、webd 和 robotd。
新機請依 [安裝與建置](docs/INSTALL.zh-TW.md) 完成設定。

## 目錄

| 路徑 | 內容 |
| --- | --- |
| `controller/` | 完整 Rust workspace、C++ catch controller、vendored bisync、IPC、webd、padd、硬體 drivers |
| `policies/` | 基本、修復版、坐姿移動、SOMA、倒立、前跳、大踏步與 Flamingo ONNX／references |
| `tools/radxa_media/` | 掌上 UI、HTTP/WebSocket gateway、鏡頭、音訊、控制交接 |
| `tools/duck_web_voice/` | 語音模型介面、DSP、播放與 Azure Realtime 整合 |
| `tools/duck_autod/`、`tools/duck_navigation/` | 額外自主／導航 adapter 原始碼 |
| `tools/duck_map_navigation/`、`tools/duck_mapping/native/` | 自主 adapter 所依賴的導航介面、原生 mapping 與 pinned upstream sources |
| `config/` | 不含個別機器校正值的範例設定與 systemd 範例 |
| `scripts/` | UI 預覽、發佈完整性檢查、telemetry 記錄器 |
| `docs/` | 安裝、功能、架構、驗證與來源紀錄 |
| `lib/` | 外部原生函式庫安裝／版本說明 |

## 文件

- [安裝與建置](docs/INSTALL.zh-TW.md)
- [Azure GPT Realtime 設定與金鑰](docs/AZURE.zh-TW.md)
- [功能、服務與限制](docs/FEATURES.zh-TW.md)
- [架構](docs/ARCHITECTURE.md)
- [驗證結果](docs/VALIDATION.md)
- [來源與授權](NOTICE.md)、[模型清單](policies/manifest.json)

軟體採 Apache-2.0，第三方授權及模型來源以 NOTICE 和來源檔為準。
內嵌運動學 MJCF 模型另保留 CC-BY-NC-SA-4.0 條款。
本 repo 不包含硬體 CAD、個別機器 home／零位校正、帳密、TLS 私鑰、錄音或磁碟映像。
首次在實機啟動前，請支撐機身並保留原始設定與可還原版本。
