#!/usr/bin/env python3
"""blackbox_to_mp4.py <session folder> [...]: incident_video.mp4 from the robot's incident_video.mjpeg, on a PC.

Plays at the real speed and shows the time of each image, both from incident_telemetry.csv (one row per image).
"""

import csv
import sys
from datetime import datetime
from pathlib import Path

import cv2


def convert(session: Path) -> Path:
    with open(session / "incident_telemetry.csv", newline="") as f:
        times = [float(row["epoch_sec"]) for row in csv.DictReader(f)]
    if len(times) < 2:
        raise ValueError(f"{session}: {len(times)} images, nothing to play")
    video = cv2.VideoCapture(str(session / "incident_video.mjpeg"))
    out_path, out = session / "incident_video.mp4", None
    for t in times:
        ok, frame = video.read()
        if not ok:      # the card was full or the power went before the last image was complete
            break
        if out is None:
            fps = (len(times) - 1) / (times[-1] - times[0])
            out = cv2.VideoWriter(str(out_path), cv2.VideoWriter.fourcc(*"mp4v"), fps, (frame.shape[1], frame.shape[0]))
        text = f"BLACKBOX REC {datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:-3]}"
        cv2.putText(frame, text, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        out.write(frame)
    if out is None:
        raise ValueError(f"{session}: no readable image")
    out.release()
    return out_path


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for folder in sys.argv[1:]:
        print(convert(Path(folder)))
