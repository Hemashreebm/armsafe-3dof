# Verification evidence

- A C++ desktop prototype checked 765 safe poses by forward and inverse kinematics. Maximum Cartesian round-trip error was 5.03 × 10⁻¹⁵ cm on the host.
- Thirteen host checks covered reachability, floor clearance, bounded waypoint storage, stale input and emergency hold.

[Command output](../logs/verification.txt) · [Generated artifact](../examples/motion.csv)

PlatformIO cross-build passed for `uno`. [Build log excerpt](../logs/board-build.txt)
