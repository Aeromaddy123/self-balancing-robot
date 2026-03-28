#!/usr/bin/env python3
"""
AI Controller — GPT-4V / Edge LLM Vision Command Interpreter
Captures camera frame every N seconds, sends to LLM, parses navigation command.

Author: AEROMADDY (Kishan Chhari)
"""

import base64
import time
import logging
import cv2
import openai  # pip install openai

log = logging.getLogger("ai_ctrl")

CAPTURE_INTERVAL = 3.0   # seconds between LLM queries
SYSTEM_PROMPT = """
You are the navigation brain of a self-balancing two-wheeled robot.
Given a camera image from the robot's perspective, output ONE command:
FWD  — move forward
BWD  — move backward
LEFT — turn left
RIGHT — turn right
STOP — stay still

Respond with ONLY the single command word and nothing else.
"""


class AIController:
    def __init__(self, bus, api_key: str = None):
        self.bus    = bus
        self.client = openai.OpenAI(api_key=api_key)
        self.cap    = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        log.info("AIController ready. Capture interval: %.1fs", CAPTURE_INTERVAL)

    def _capture_b64(self) -> str | None:
        ret, frame = self.cap.read()
        if not ret:
            return None
        _, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
        return base64.b64encode(buf.tobytes()).decode()

    def _query_llm(self, b64_img: str) -> str:
        response = self.client.chat.completions.create(
            model="gpt-4o",
            messages=[
                {"role": "system", "content": SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": [
                        {"type": "text",       "text": "What should the robot do?"},
                        {"type": "image_url",  "image_url": {
                            "url": f"data:image/jpeg;base64,{b64_img}",
                            "detail": "low"
                        }}
                    ]
                }
            ],
            max_tokens=10
        )
        return response.choices[0].message.content.strip().upper()

    def run(self):
        log.info("AI mode active — querying LLM every %.1fs", CAPTURE_INTERVAL)
        while True:
            t0    = time.time()
            img64 = self._capture_b64()
            if img64:
                try:
                    cmd = self._query_llm(img64)
                    if cmd in ("FWD", "BWD", "LEFT", "RIGHT", "STOP"):
                        log.info("LLM → CMD:%s", cmd)
                        self.bus.send(f"CMD:{cmd}")
                    else:
                        log.warning("Unexpected LLM response: %s", cmd)
                except Exception as e:
                    log.error("LLM query failed: %s", e)
            elapsed = time.time() - t0
            time.sleep(max(0, CAPTURE_INTERVAL - elapsed))
