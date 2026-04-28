# MAVLink Replay

`mavlink_replay.py` integrates with the same telemetry formats every
modern autopilot ecosystem produces.

## Supported formats

| Extension | Source                           | Messages preferred                       |
|-----------|----------------------------------|-----------------------------------------|
| `.tlog`   | MAVProxy / QGroundControl       | `GLOBAL_POSITION_INT`, `GPS_RAW_INT`    |
| `.bin`    | ArduPilot DataFlash on-board log | `GPS`, `POS`, `AHR2`, `GLOBAL_POSITION_INT` |
| `.log`    | ArduPilot legacy text log        | same as `.bin`                          |

## Replay a log

```python
from mavlink_replay import load_mavlink_log
from conflict_checker import UAVDeconflictionSystem

wps = load_mavlink_log("data/sample_flight_delhi.tlog",
                      sample_hz=1.0,
                      max_waypoints=300)

system = UAVDeconflictionSystem(safety_radius=10.0)
print(system.check_conflicts(wps, []))
```

## Generate a synthetic log

Useful for CI, demos, and the test suite.

```python
from mavlink_replay import generate_synthetic_tlog

waypoints = [
    {"lat": 28.6139, "lon": 77.2090 + 0.0001 * i,
     "alt": 100.0, "time": float(i)}
    for i in range(60)
]
generate_synthetic_tlog("synthetic.tlog", waypoints)
```

The output is real MAVLink2 wire format — `mavlogdump.py`, `MAVExplorer`,
and QGroundControl all open it.

## Live SITL

Pump live PX4/ArduPilot SITL telemetry into the engine:

```bash
# In one terminal: PX4 SITL
make px4_sitl gazebo

# In another: the bridge
python px4_sitl_bridge.py --connect udp:127.0.0.1:14550
```

You'll see 1 Hz status updates as the simulated drone flies.
