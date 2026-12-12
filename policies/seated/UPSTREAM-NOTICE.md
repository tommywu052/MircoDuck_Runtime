# 來源、署名與修改記錄

* OpenMicroDuck 軟體及本專案坐姿控制的適配，見 https://github.com/JoyandAI/OpenMicroDuck 。保留本專案原始署名與雙授權說明於 licenses/。包中為控制軟體、策略權重與步態數據，沒有 CAD、STL 或韌體映像。
* 模型的訓練起點是 rocPAI-Forge/microduck_rl_unilab 的 Scoot round 4，固定修訂 5e5650520a1491f02f628819b81cc150aaa44503，examples/scoot/model_2999.pt。上游倉庫採 Apache License 2.0。範例註明坐姿移動參考 Vottivott/microduck-playground 的 MicroDock v2。來源：https://github.com/rocPAI-Forge/microduck_rl_unilab/tree/5e5650520a1491f02f628819b81cc150aaa44503/examples/scoot 。
* 本專案以一號機的 MuJoCo 與 HD1910 模型續訓、增加多方向與轉向相位，匯出三個 ONNX，並加入方向步態係數與搖桿交接。此公開版於 2026-12-02 移除 reverse.onnx 內的本機訓練路徑，並同步公開版控制器的模型識別碼。實機原始檔 SHA-256 是 4f1f4228e2b9a63aa8dac8b1040cb92f9ab56ca6a870382197695a84f071ef1e。
* robotd 源自 Pollen Robotics 的 MicroDuck 專案，https://github.com/pollen-robotics/microduck 。差異檔針對 OpenMicroDuck 一號機客製 R8.3 的 robotd 和 IPC 資料結構加入坐姿移動；實機已測版本識別碼為 fe27cfb2a8c75828。Kissqy 的坐下模型由接收者自備。
* 再散布時請保留適用的授權、署名與修改記錄。若後續修改本套件，也請標示修改內容。
