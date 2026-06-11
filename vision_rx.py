import socket
import struct
import threading
import time

import cv2
import numpy as np

# Modify these properties if you want to run the server remotely for example
SIM_SERVER_UDP_IP = "0.0.0.0"
SIM_SERVER_UDP_PORT = 5600
FRAME_WIDTH = 640
FRAME_HEIGHT = 360

MIN_GATE_AREA = 800
MAX_GATE_AREA_RATIO = 0.85

class VisionRX:

    def __init__(self, data):
        self.data = data
        self.thread = threading.Thread(
            target=self._vision_loop,
            daemon=False
        )
        self.is_running = True
        self.thread.start()

    def get_thread_for_join(self):
        self.is_running = False
        return self.thread

    def _vision_loop(self):
        header_format = "<IHHIIQ"
        header_sz = struct.calcsize(header_format)
        frames = {}  # frame_id -> received associated frame data

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.5)
        sock.bind((SIM_SERVER_UDP_IP, SIM_SERVER_UDP_PORT))
        print("Listening for camera frames...")

        while self.is_running:
            try:
                packet, addr = sock.recvfrom(65536)  # max UDP size
            except socket.timeout:
                continue

            header = packet[:header_sz]
            payload = packet[header_sz:]

            # frame_id - identifier for this vision frame
            # chunk_id - identifier for this chunk packet of data of this frame
            # total_chunks - total number of chunk packets that make up this frame
            # jpeg_size - full size of jpeg data
            # payload_size - size of this packet
            # sim_time_ns - frame's epoch timestamp in ns on the server
            frame_id, chunk_id, total_chunks, jpeg_size, payload_size, sim_time_ns = struct.unpack(header_format, header)

            if frame_id not in frames:
                frames[frame_id] = {
                    "chunks": {},
                    "total": total_chunks,
                    "size": jpeg_size,
                    "time": sim_time_ns
                }

            frames[frame_id]["chunks"][chunk_id] = payload

            # Check if frame is complete
            if len(frames[frame_id]["chunks"]) == total_chunks:
                jpeg_bytes = bytearray()

                frame_complete = True
                for i in range(total_chunks):
                    if i not in frames[frame_id]["chunks"]:
                        print('Missing packet %s in frame %s' % (i, frame_id,))
                        frame_complete = False
                        continue
                    jpeg_bytes.extend(frames[frame_id]["chunks"][i])

                if not frame_complete:
                    del frames[frame_id]
                    continue

                img_array = np.frombuffer(jpeg_bytes, dtype=np.uint8)
                image = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
                if image is not None:
                    self.process_frame(frame_id, image)
                else:
                    print(f"Failed to decode frame: {frame_id}")

                del frames[frame_id]

        sock.close()

    def process_frame(self, frame_id, img):
        detection = detect_gate(img)
        detection["frame_id"] = frame_id
        self.data["latest_frame"] = {
            "frame_id": frame_id,
            "shape": img.shape,
            "updated_at": time.time(),
        }
        self.data["gate_detection"] = detection


def detect_gate(img):
    height, width = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # Round 1 gates are expected to be high contrast. These masks favor bright
    # whites plus saturated colored gate edges, then geometry filters the result.
    white_mask = cv2.inRange(hsv, np.array([0, 0, 150]), np.array([180, 90, 255]))
    color_mask = cv2.inRange(hsv, np.array([0, 60, 80]), np.array([180, 255, 255]))
    mask = cv2.bitwise_or(white_mask, color_mask)

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    max_area = float(width * height) * MAX_GATE_AREA_RATIO

    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_GATE_AREA or area > max_area:
            continue

        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            continue

        aspect = w / float(h)
        if aspect < 0.55 or aspect > 1.8:
            continue

        rect_area = w * h
        extent = area / float(rect_area)
        if extent < 0.12:
            continue

        center_x = x + w * 0.5
        center_y = y + h * 0.5
        center_error_x = (center_x - width * 0.5) / (width * 0.5)
        center_error_y = (center_y - height * 0.5) / (height * 0.5)
        size_score = min(rect_area / float(width * height), 1.0)
        center_score = max(0.0, 1.0 - 0.45 * abs(center_error_x) - 0.35 * abs(center_error_y))
        score = size_score * 0.7 + center_score * 0.3

        approx = cv2.approxPolyDP(contour, 0.03 * cv2.arcLength(contour, True), True)
        candidate = {
            "visible": True,
            "frame_id": None,
            "bbox": (int(x), int(y), int(w), int(h)),
            "center": (float(center_x), float(center_y)),
            "center_error": (float(center_error_x), float(center_error_y)),
            "area": float(area),
            "extent": float(extent),
            "score": float(score),
            "corners": approx.reshape(-1, 2).astype(float).tolist() if len(approx) >= 4 else [],
            "updated_at": time.time(),
        }

        if best is None or candidate["score"] > best["score"]:
            best = candidate

    if best is None:
        return {
            "visible": False,
            "updated_at": time.time(),
        }

    return best
