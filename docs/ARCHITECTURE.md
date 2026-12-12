# Runtime architecture

```mermaid
flowchart LR
  Browser[Handheld UI] --> Gateway[Python gateway :8097 / :8443]
  Local[Local UI proxy :8097] --> Gateway
  Gateway --> Webd[Rust webd :18090]
  Webd --> IPC[Unix socket /run/robotd.sock]
  IPC --> Robotd[Rust robotd: single motor owner]
  Pad[Bluetooth padd] --> IPC
  Robotd --> Drivers[HD1910 or XL330 + IMU]
  Models[ONNX policies / SOMA references / native catch] --> Robotd
  Gateway --> Voice[Optional voice / camera :19543]
  Gateway --> Auto[Optional autonomous :8096 / navigation :8093]
```

The gateway validates commands, owns the browser control lease and handles disconnect/deadman stops.
The daemon owns scheduling, inference, limits and motor writes. Removing a UI button does not remove
the corresponding IPC capability. Source in `controller/` includes the original controller pipeline
and local action extensions, not just a binary wrapper. C++ catch code is built by robotd/build.rs;
the shell-capture ONNX is embedded by duck-control. Per-robot calibration stays outside releases.

The optional Python adapters preserve their original sibling layout under tools/ so local imports
resolve without changing sys.path contracts. External hub/cloud services are separate deployments.
