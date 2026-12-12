# 功能與服務對照

| 功能 | 載入條件／服務 | 限制 |
| --- | --- | --- |
| 站姿、行走、頭部、停止 | robotd + webd :18090 + gateway :8097/8443 | 必須保有唯一 motor owner 與正確校正 |
| 基本姿態與踢球／翻滾 | config 中 policy 路徑 | alpha 家族通常 61 維觀測、14 維輸出，啟動時檢查 |
| 坐姿移動（stick_follow） | DUCK1_SEATED_TRIAL；`policies/seated/` 三個 ONNX；內嵌方向步態係數 | 坐穩後跟隨搖桿；支援前後、側移、斜移與轉向，放開收腿 |
| 手柄六動作快捷映射 | padd `--duck1-actions`；既有控制仲裁 socket 與 robotd | 需載入對應策略；完整按鍵、原按鍵保留與啟用方式見下文 |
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

## 坐姿移動（stick_follow）

「坐下／站起」與「坐著移動」是兩項功能。前者切換姿態，後者在坐姿中依搖桿命令選擇
前進、後退、左右側移、斜向、原地旋轉或曲線移動，持續推桿可持續移動，放開後收腿。
手柄的十字鈕下保留坐下／站起；掌上 UI 也可先按坐下，再使用原本的移動／轉向搖桿。

啟用方式：在 robotd 的環境設定加入：

```ini
DUCK1_SEATED_TRIAL=/opt/microduck-runtime/policies/seated/policy.onnx
```

控制器會從相同目錄讀取 `turn.onnx` 與 `reverse.onnx`；`cycles.json` 為配套步態係數，
相同係數已編入 `controller/robotd/src/omni_constants.rs`。保留原本行走與坐下策略，
以 `Mode::Walk` 啟動；`robot.modelApi` 的 `seated_omni_trial.mode` 應為 `stick_follow`。
本 repo 的 `policies/repaired/sitstand.onnx` 與此套件已驗證的坐下模型雜湊相同。

操作時先坐下，搖桿回中約六秒，坐穩後小幅推桿。快速大幅反向會先從量測到的姿勢收腿、
坐穩後接續新方向；斷線、姿態或電量條件不符時由控制器拒絕／停止移動。
原套件紀錄中，使用者已實測前進、後退、左右移動與持續推桿；斜移、曲線與旋轉為程式支援能力，
不據此宣稱本次已重新實測所有方向。來源與適配條件見
[坐姿套件說明](../policies/seated/UPSTREAM-README-zh-TW.md)。

## 手柄六動作快捷映射

![飛智沙漠狐 × MicroDuck 新版手柄操作指南](../assets/guides/flydigi-microduck-gamepad-20261212.png)

[開啟原尺寸操作圖](../assets/guides/flydigi-microduck-gamepad-20261212.png)

這是 2026-12-11 準備、2026-12-12 一號機部署紀錄確認啟用的新版動作映射。
它讓手柄請求 robotd 已有的不同動作策略，不是更換行走模式的選單。

| 按鍵 | 新映射 | 再次操作／備註 |
| --- | --- | --- |
| LB | 原地大踏步 `march` | 執行中再按可停止 |
| RB | 前跳 C1 `replica_hop_c1` | 手動單次觸發 |
| LB + RB | SOMA 踏步 `soma_step` | 140 ms 內同時按住視為組合鍵，僅送 SOMA |
| A 快按兩下 | 單腳站立 `flamingo` | 既有 `flamingo_catch` 的相容別名；執行中再雙擊可提前落腳 |
| 十字鈕上 | 側傾修正倒立 `headstand_capture` | 單次觸發 |
| X 快按兩下 | 側翻 `tumble` | 雙擊後按住不會變成連續前翻 |

原本 A 單按撿拾、X 單按前翻保留；為辨識雙擊，單按在放開後約 300 ms 才送出。
X 按住超過 350 ms 沿用連續前翻。LB／RB 單鍵約等 140 ms 判定組合鍵。
Start 啟停、Y 頭部模式、B 機身姿態模式、十字下坐下／站起、RT／LT 嘴部與發聲，
以及既有搖桿速度參數保留。新版 LB／RB 取代左右踢快捷鍵，踢球仍可由 UI／API 觸發；
十字上也不再長按切換 walk／roller。

新版功能已整合進 `controller/padd/src/{main,gestures,action_ipc}.rs`，建置：

```bash
cd controller
cargo build --locked --release -p padd
```

在既有 padd 服務的完整 ExecStart 參數中加入 `--duck1-actions`，並保留原本的
`--socket`（既有語音／手柄仲裁 socket）、`--tap-socket` 及速度設定。
`--action-state-socket /run/robotd.sock` 指定只讀狀態來源；控制請求仍走原本 `--socket`。
先以 `systemctl cat padd` 核對自己的設定，勿同時啟動第二個 padd。
未加 `--duck1-actions` 時保留原映射。

六動作在 Drive 行走控制模式、搖桿回中、RT／LT 放開且健康狀態允許時才接受。
斷線、切換模式或衝突按鍵會取消待判定操作，不排隊補送。
單腳站立沿用 robotd 原生能力，不啟動網頁單腳測試頁的專用錄製流程。
歷史部署紀錄確認新版服務與 27 項 ARM64 模擬 socket 測試通過；實際六種動作未由該部署測試觸發。
