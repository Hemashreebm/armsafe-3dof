# ArmSafe-3DOF

Three-Axis Arm Kinematics and Motion Interlocks. A C++ desktop prototype checked 765 safe poses by forward and inverse kinematics. Maximum Cartesian round-trip error was 5.03 × 10⁻¹⁵ cm on the host.

[Architecture](docs/ARCHITECTURE.md) · [Curriculum](docs/SYLLABUS_MAPPING.md) · [Evidence](docs/TEST_EVIDENCE.md) · [Status](STATUS.md)

## Reproduce

Use `pio run -e uno` to cross-build the Arduino Uno telemetry adapter. The model uses a 10 cm upper arm, 8 cm forearm and 5 cm shoulder height. The waypoint buffer uses RAM.

```powershell
py scripts/verify.py
```

Use `python3 scripts/verify.py` on other platforms.

## Results and scope

- Thirteen host checks covered reachability, floor clearance, bounded waypoint storage, stale input and emergency hold.

Independent reconstruction from concepts described in a four-person academic review. The 765-case host run belongs to this reconstruction. Individual team contributions are unconfirmed.
