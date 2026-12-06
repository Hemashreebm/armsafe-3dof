# Architecture

```mermaid
flowchart LR
    A["Target or waypoint"] --> B["Kinematics and motion limits"] --> C["Bounded position and serial output"]
```

Use `pio run -e uno` to cross-build the Arduino Uno telemetry adapter. The model uses a 10 cm upper arm, 8 cm forearm and 5 cm shoulder height. The waypoint buffer uses RAM.

| Connection | Pin |
|---|---|
| X, Y and Z | A0, A1 and A2 |
| Hold, record and replay | D2, D3 and D4 |
| Joint telemetry | UART |
