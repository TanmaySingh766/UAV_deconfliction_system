"""
px4_sitl_bridge.py
──────────────────
Tactical bridge: pump live MAVLink telemetry from a PX4 / ArduPilot SITL
(or any UDP MAVLink endpoint, including a real autopilot via SiK radio,
mavlink-router, or USB serial) into the deconfliction engine.

Two modes
─────────
1. CLI mode (`python px4_sitl_bridge.py --connect udp:127.0.0.1:14550`)
   Subscribes to GLOBAL_POSITION_INT, builds a rolling 60-second
   trajectory window, and runs UAVDeconflictionSystem.check_conflicts
   against a configurable set of "other drone" trajectories. Prints
   conflict status to stdout at 1 Hz.

2. Library mode
       bridge = PX4Bridge("udp:127.0.0.1:14550", system, others=…)
       bridge.start()
       …
       bridge.latest_status   # dict, latest engine result
       bridge.window           # list of WGS84 waypoints (rolling)
       bridge.stop()

The bridge reads in a background thread so the main process can also
serve the FastAPI app, push frames over the websocket, etc.

Why this matters
────────────────
PX4-Autopilot ships a SITL Gazebo environment that emits MAVLink at
14540/14550 by default (`make px4_sitl gazebo`). ArduPilot does the
same with `sim_vehicle.py`. Using this bridge you can demo the full
tactical loop end-to-end on a laptop with no real airframe.
"""

from __future__ import annotations

import argparse
import threading
import time
from collections import deque
from collections.abc import Callable
from typing import Any

try:
    from pymavlink import mavutil

    _HAS_PYMAVLINK = True
except ImportError:
    _HAS_PYMAVLINK = False

from conflict_checker import DroneModel, UAVDeconflictionSystem


class PX4Bridge:
    """Streams MAVLink telemetry into the deconfliction engine."""

    def __init__(
        self,
        connect: str = "udp:127.0.0.1:14550",
        system: UAVDeconflictionSystem | None = None,
        others: list[list[dict]] | None = None,
        window_seconds: float = 60.0,
        evaluate_hz: float = 1.0,
        on_status: Callable[[dict[str, Any]], None] | None = None,
    ):
        if not _HAS_PYMAVLINK:
            raise ImportError("pymavlink is required. pip install pymavlink")
        self.connect_str = connect
        self.system = system or UAVDeconflictionSystem(
            safety_radius=10.0, drone_model=DroneModel(max_speed_mps=30.0)
        )
        self.others = others or []
        self.window_seconds = float(window_seconds)
        self.evaluate_hz = float(evaluate_hz)
        self.on_status = on_status

        self.window: deque[dict] = deque()
        self.latest_status: dict[str, Any] = {"status": "idle"}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._t0_boot_ms: int | None = None

    # ── Lifecycle ───────────────────────────────────────────────────────
    def start(self):
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    # ── Background loop ─────────────────────────────────────────────────
    def _run(self):
        mlog = mavutil.mavlink_connection(self.connect_str)
        # Wait for heartbeat so we know what system_id the autopilot uses
        try:
            mlog.wait_heartbeat(timeout=5)
        except Exception:
            pass
        last_eval = 0.0
        period = 1.0 / max(self.evaluate_hz, 0.01)

        while not self._stop.is_set():
            msg = mlog.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
            if msg is not None:
                wp = self._msg_to_wp(msg)
                if wp is not None:
                    self._append(wp)

            now = time.time()
            if now - last_eval >= period and len(self.window) >= 2:
                last_eval = now
                try:
                    result = self.system.check_conflicts(list(self.window), self.others)
                    self.latest_status = result
                    if self.on_status is not None:
                        try:
                            self.on_status(result)
                        except Exception:
                            pass
                except Exception as exc:
                    self.latest_status = {"status": "error", "error": str(exc)}
            time.sleep(0.01)
        try:
            mlog.close()
        except Exception:
            pass

    def _msg_to_wp(self, msg) -> dict | None:
        lat = msg.lat * 1e-7
        lon = msg.lon * 1e-7
        if abs(lat) < 1e-3 and abs(lon) < 1e-3:
            return None
        if self._t0_boot_ms is None:
            self._t0_boot_ms = msg.time_boot_ms
        t = (msg.time_boot_ms - self._t0_boot_ms) / 1000.0
        return {
            "lat": lat,
            "lon": lon,
            "alt": msg.alt * 1e-3,
            "time": float(t),
        }

    def _append(self, wp: dict):
        # Strictly increasing time
        if self.window and wp["time"] <= self.window[-1]["time"]:
            wp["time"] = self.window[-1]["time"] + 0.001
        self.window.append(wp)
        # Trim to window
        cutoff = wp["time"] - self.window_seconds
        while self.window and self.window[0]["time"] < cutoff:
            self.window.popleft()


# ──────────────────────────────────────────────────────────────────────────
#  CLI
# ──────────────────────────────────────────────────────────────────────────
def _cli():
    p = argparse.ArgumentParser(description="Bridge PX4/ArduPilot SITL into UAV deconfliction.")
    p.add_argument(
        "--connect",
        default="udp:127.0.0.1:14550",
        help="pymavlink connection string (udp/tcp/serial)",
    )
    p.add_argument("--safety-radius", type=float, default=10.0)
    p.add_argument("--evaluate-hz", type=float, default=1.0)
    p.add_argument("--duration", type=float, default=0.0, help="0 = run until Ctrl-C")
    args = p.parse_args()

    system = UAVDeconflictionSystem(
        safety_radius=args.safety_radius, drone_model=DroneModel(max_speed_mps=30.0)
    )

    def show(r):
        print(
            f"[t={time.strftime('%H:%M:%S')}] "
            f"status={r['status']} "
            f"conflicts={len(r.get('conflicts', []))} "
            f"window={r['summary'].get('total_conflicts', 0)}"
        )

    bridge = PX4Bridge(
        connect=args.connect, system=system, evaluate_hz=args.evaluate_hz, on_status=show
    )
    bridge.start()
    try:
        if args.duration > 0:
            time.sleep(args.duration)
        else:
            while True:
                time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()


if __name__ == "__main__":
    _cli()
