# Release validation — 2026-12-12

The later [clean-install and completeness audit](INSTALL-AUDIT.zh-TW.md) adds voice provisioning,
all shipped ONNX inference, release linking, native helpers, ZIP validation, a real WebSocket/FakeIo
smoke test and a full-history Gitleaks scan. The earlier results below describe the initial release.

Performed locally on the prepared source tree, without robot motion or Azure requests:

| Check | Result |
| --- | --- |
| Linux cargo check, locked dependencies | robotd, webd, robotctl, padd, tof, native laser and autonomous brain passed |
| Linux Rust unit tests | duck-control 108; duck-ipc-proto 49; robotd 111 — 268 passed |
| Python handheld gateway tests | 32 passed; lease ownership, validation, disconnect/deadman and stream handling |
| Linux local subprocess transport | 9 passed |
| Release utility tests | Azure config/privacy 2; offline UI preview 1; Linux read-only recorder 1 passed |
| JavaScript syntax | 9 handheld/native UI files passed node --check |
| Release integrity validator | Python/JSON/TOML parse, UI asset references, removed buttons, expected model hashes and policy manifest passed |
| Credential review | No private configuration files copied; token/private-key pattern scan passed; literal credential assignments reviewed |

The prepared controller source initially had two old RobotState test fixtures missing four optional
fields added by local extensions. Those fixtures were brought up to date; the motor path was unchanged.
Missing original webd static assets were restored from the preserved controller base. The first
Flamingo candidate did not match the native controller's digest; it was replaced with the archived,
exact R8.3 actor before release. Dated Python experiment tests requiring private fixtures are excluded.
The first clean CI run also identified an undeclared Pillow import used by the workbench gateway;
Pillow is now declared in the base requirements rather than relying on the developer machine's packages.

Current public UI keeps headstand_capture and removes headstand_sustain / headstand_crown buttons.
The underlying IPC capabilities and models remain. Offline preview HTTP serves assets and returns 503
for hardware APIs. The recorder test uses a fake Unix socket and asserts it sends only robot.subscribe.

The robot at its saved LAN address was unreachable over SSH during this release. No new hardware,
audio/camera, Azure billing/network, ARM64 build or SD-card installation validation is claimed.
Linux compilation and unit tests used the local x86_64 WSL toolchain. Existing deployment records are
historical evidence, not fresh physical qualification. Re-run physical checks on the intended robot.

The last inspected Duck 1 voice status snapshot (2026-12-03) reports voice_backend=realtime.
The code supports an optional external Hub; actual current backend requires a fresh robot status check.

## Seated motion and gamepad profile follow-up — 2026-12-12

The user's README update was fast-forwarded before adding the seated stick-follow and gamepad entries.
The release now includes all three seated ONNX actors and matching cycles.json, with their original
source notices/licenses. The seated reverse model uses the existing public export with local training
paths removed; only its reported file digest in omni_constants.rs changed, not the controller math.
Release validation checks all four seated digests against the compiled identifiers.

The preserved six-action gesture/IPC implementation is now integrated into padd behind the opt-in
`--duck1-actions` flag. Its 27 gesture, safety, mock socket and existing tap tests passed on Linux.
The robotd test suite was also rerun after the seated model identity update. No robot service or
physical movement was changed during this documentation/source follow-up.
