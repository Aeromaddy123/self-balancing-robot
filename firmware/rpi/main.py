#!/usr/bin/env python3
"""
Self-Balancing Robot — Raspberry Pi 4 Main Orchestrator
Manages operating mode switching and serial communication with Arduino Nano.

Modes:
  manual     — Wi-Fi control via laptop (WebSocket server)
  follow     — MediaPipe human-following at 15fps
  navigate   — ROS2 LiDAR SLAM point-to-point navigation
  ai         — Edge LLM / GPT-4V vision command interpretation

Usage:
  python3 main.py --mode manual
  python3 main.py --mode follow
  python3 main.py --mode navigate --goal "3.5,0.0"
  python3 main.py --mode ai

Author: AEROMADDY (Kishan Chhari)
"""

import argparse
import serial
import threading
import time
import logging

logging.basicConfig(level=logging.INFO,
                    format="%(asctime)s [%(levelname)s] %(message)s")
log = logging.getLogger("robot")

SERIAL_PORT  = "/dev/ttyUSB0"   # Arduino Nano via USB-UART
SERIAL_BAUD  = 115200

# ── Shared state ──────────────────────────────────────────────────────────────
class RobotBus:
    def __init__(self):
        self.tilt_angle  = 0.0
        self.tilt_rate   = 0.0
        self.position    = 0.0
        self.velocity    = 0.0
        self.active_mode = None
        self._lock       = threading.Lock()
        self.ser         = None

    def connect(self):
        self.ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=0.1)
        time.sleep(1.5)  # Wait for Arduino reset
        log.info("Arduino connected on %s", SERIAL_PORT)

    def send(self, cmd: str):
        if self.ser and self.ser.is_open:
            self.ser.write((cmd + "\n").encode())

    def read_state_loop(self):
        """Background thread: continuously parse Arduino STATE: messages."""
        while True:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
                if line.startswith("STATE:"):
                    parts = line[6:].split(",")
                    if len(parts) == 4:
                        with self._lock:
                            self.tilt_angle = float(parts[0])
                            self.tilt_rate  = float(parts[1])
                            self.position   = float(parts[2])
                            self.velocity   = float(parts[3])
            except Exception:
                pass

bus = RobotBus()

# ── Mode: Manual (Wi-Fi WebSocket) ────────────────────────────────────────────
def run_manual():
    """Start a WebSocket server so a laptop/phone can send drive commands."""
    import asyncio, websockets, json

    async def handler(ws, path):
        log.info("Manual client connected")
        async for msg in ws:
            data = json.loads(msg)
            cmd  = data.get("cmd", "STOP").upper()
            bus.send(f"CMD:{cmd}")
            log.debug("← %s", cmd)

    async def serve():
        log.info("Manual mode — WebSocket on ws://0.0.0.0:8765")
        async with websockets.serve(handler, "0.0.0.0", 8765):
            await asyncio.Future()

    asyncio.run(serve())

# ── Mode: Human Following (MediaPipe) ─────────────────────────────────────────
def run_follow():
    from human_follower import HumanFollower
    follower = HumanFollower(bus)
    follower.run()

# ── Mode: Autonomous Navigation (ROS2 / LiDAR SLAM) ──────────────────────────
def run_navigate(goal_str):
    from lidar_nav import LidarNavigator
    gx, gy = map(float, goal_str.split(","))
    nav = LidarNavigator(bus, goal=(gx, gy))
    nav.run()

# ── Mode: AI Intelligence (GPT-4V / Edge LLM) ────────────────────────────────
def run_ai():
    from ai_controller import AIController
    controller = AIController(bus)
    controller.run()

# ── Entry Point ───────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="Self-Balancing Robot Controller")
    parser.add_argument("--mode",
                        choices=["manual", "follow", "navigate", "ai"],
                        required=True,
                        help="Operating mode")
    parser.add_argument("--goal",
                        default="1.0,0.0",
                        help="Navigate mode goal: 'x,y' in metres")
    parser.add_argument("--port",
                        default=SERIAL_PORT,
                        help="Arduino serial port")
    args = parser.parse_args()

    # Connect to Arduino
    bus.connect()
    reader = threading.Thread(target=bus.read_state_loop, daemon=True)
    reader.start()

    log.info("Starting mode: %s", args.mode)
    bus.active_mode = args.mode

    try:
        if args.mode == "manual":
            run_manual()
        elif args.mode == "follow":
            run_follow()
        elif args.mode == "navigate":
            run_navigate(args.goal)
        elif args.mode == "ai":
            run_ai()
    except KeyboardInterrupt:
        log.info("Shutting down…")
        bus.send("CMD:STOP")

if __name__ == "__main__":
    main()
