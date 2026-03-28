#!/usr/bin/env python3
"""
Human Follower — MediaPipe Pose Detection
Tracks nearest person and sends drive commands to Arduino.

Target distance: 0.5–2.0m
Frame rate: ~15fps (640×480, Pi Camera V2)
Logic: Centre person's bounding box → proportional steer + drive bias

Author: AEROMADDY (Kishan Chhari)
"""

import cv2
import mediapipe as mp
import numpy as np
import time
import logging

log = logging.getLogger("follower")

# ── Tuning ────────────────────────────────────────────────────────────────────
FRAME_W        = 640
FRAME_H        = 480
TARGET_BBOX_H  = 0.45   # Normalised height when 1m away (calibrate for your setup)
BBOX_H_CLOSE   = 0.60   # Stop and back off if larger than this
BBOX_H_FAR     = 0.20   # Drive forward if smaller than this

CENTER_DEADBAND = 0.08  # Fraction of frame width — ignore small horizontal offsets

FOLLOW_FPS     = 15
FRAME_PERIOD   = 1.0 / FOLLOW_FPS

mp_pose = mp.solutions.pose


class HumanFollower:
    def __init__(self, bus):
        self.bus  = bus
        self.pose = mp_pose.Pose(
            min_detection_confidence=0.6,
            min_tracking_confidence=0.5,
            model_complexity=0
        )
        self.cap  = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  FRAME_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_H)
        self.cap.set(cv2.CAP_PROP_FPS, FOLLOW_FPS)
        log.info("HumanFollower initialised — camera open: %s", self.cap.isOpened())

    def run(self):
        log.info("Human-following mode active")
        t_last = time.time()
        while True:
            now = time.time()
            if now - t_last < FRAME_PERIOD:
                continue
            t_last = now

            ret, frame = self.cap.read()
            if not ret:
                log.warning("Camera read failed")
                time.sleep(0.05)
                continue

            frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results   = self.pose.process(frame_rgb)

            if not results.pose_landmarks:
                self.bus.send("CMD:STOP")
                continue

            lm = results.pose_landmarks.landmark

            # Estimate bounding box from shoulder/hip/knee landmarks
            xs = [lm[mp_pose.PoseLandmark.LEFT_SHOULDER].x,
                  lm[mp_pose.PoseLandmark.RIGHT_SHOULDER].x]
            ys = [lm[mp_pose.PoseLandmark.LEFT_SHOULDER].y,
                  lm[mp_pose.PoseLandmark.RIGHT_SHOULDER].y,
                  lm[mp_pose.PoseLandmark.LEFT_HIP].y,
                  lm[mp_pose.PoseLandmark.RIGHT_HIP].y]

            cx    = float(np.mean(xs))      # Normalised centre-x (0–1)
            h_est = max(ys) - min(ys)       # Rough height proxy

            # Lateral error → steering
            lateral_err = cx - 0.5         # +ve = person to right

            # Distance proxy → drive
            if h_est > BBOX_H_CLOSE:
                drive_cmd = "BWD"
            elif h_est < BBOX_H_FAR:
                drive_cmd = "FWD"
            else:
                drive_cmd = "STOP"

            # Steer
            if abs(lateral_err) > CENTER_DEADBAND:
                steer_cmd = "RIGHT" if lateral_err > 0 else "LEFT"
                self.bus.send(f"CMD:{steer_cmd}")
            else:
                self.bus.send(f"CMD:{drive_cmd}")

        self.cap.release()
