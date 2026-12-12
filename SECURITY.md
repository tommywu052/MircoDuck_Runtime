# Security

Do not commit SSH passwords, cloud tokens, private TLS/signing keys, recordings, or per-unit calibration.
Run `python scripts/validate_release.py` before proposing a release. Git ignore rules are a backstop,
not an access-control system. Use the controller on a trusted LAN; the gateway is not an authenticated
Internet-facing control service. Report suspected credential exposure privately to the maintainer.
