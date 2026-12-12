# Azure GPT Realtime 設定與金鑰

2026-12-03 保存的一號機唯讀狀態紀錄回報 `voice_backend=realtime`。
程式透過 Azure OpenAI Realtime API 進行語音與看圖，模型使用自己的 Azure deployment name。
此後端不是 OpenAI 個人 ChatGPT 訂閱，須自行設定 Azure 資源與金鑰。
本次機器無法連線，因此無法確認紀錄之後是否曾改過後端。

## 私有 JSON 設定

```bash
cp config/voice.example.json config/voice.local.json
chmod 600 config/voice.local.json
```

編輯自己的 endpoint、API key、deployment；範例 `gpt-realtime` 是部署名稱範例，必須與 Azure
實際部署一致。`REALTIME_VOICE` 依自己的模型可用 voice 調整。

```bash
python tools/radxa_media/app.py --local --robot-id 1 --robot-host localhost \
  --port 19543 --models /opt/microduck-runtime/models \
  --state /var/lib/radxa-conversation --voice-backend realtime \
  --config-json /opt/microduck-runtime/config/voice.local.json
```

原有板端服務使用 `/etc/robot/voice-config.json`，可繼續保留這個私有路徑；不必為開源而搬移或
重寫現有機器的 key。安裝服務時用 `--config-json` 指向實際私有檔案。

## 環境變數方式

也可參考 `config/azure.env.example`，把實際值存到 repo 外、權限 600 的 systemd EnvironmentFile。
此方式啟動 app 時省略 `--config-json` 與 `--config-source`，才會讀取環境變數。
`--voice-backend realtime` 優先於 `DUCK_VOICE_BACKEND`；未設定時預設 realtime。

## 公開版處理

- 公開範例 key 為空；沒有複製現有私有 Azure 設定檔或環境變數值。
- `.gitignore` 排除 `voice.local.json`、`.env`、私鑰與本機 runtime.env。
- 網頁的 `/voice/config` 僅回傳 configured / model / demo，API key 留在服務端。
- `scripts/test_voice_config.py` 以假的 sentinel 驗證 API 回應不含 key；不呼叫 Azure。
- `scripts/validate_release.py` 在本機發佈前檢查疑似 token 與私鑰格式；設定模板也納入檢查。

外部 Voice Hub 模式保留為選用整合，其設定在 `tools/radxa_media/voice-hub.env.example`。
本次不修改實機現有後端或 key。
