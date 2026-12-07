"""Find cube candidates in the original Z5 USB live view. C samples a cube, Q quits."""
import argparse
import time
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from camera import RUNS, exclusive_camera

WINDOW = "Z5 cube test"
PERIOD = 1 / 15


@dataclass
class Reference:
    color: np.ndarray
    tolerance: np.ndarray
    side: float

    @classmethod
    def from_box(cls, frame, box):
        x, y, w, h = box
        if min(w, h) < 8:
            raise ValueError("Select a whole cube at least 8 pixels wide and high.")
        patch = frame[y+h//4:y+h-h//4, x+w//4:x+w-w//4]
        colors = cv2.cvtColor(patch, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(float)
        median = np.median(colors, axis=0)
        spread = np.percentile(np.abs(colors - median), 80, axis=0)
        tolerance = np.clip(2 * spread, [40, 14, 14], [65, 30, 30])
        return cls(median, tolerance, (w * h) ** 0.5)


def detect(frame, ref):
    lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    low = np.clip(ref.color - ref.tolerance, 0, 255).astype(np.uint8)
    high = np.clip(ref.color + ref.tolerance, 0, 255).astype(np.uint8)
    mask = cv2.inRange(lab, low, high)
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    boxes = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if not (0.16 * ref.side**2 <= area <= 3.6 * ref.side**2):
            continue
        (_, _), (w, h), _ = cv2.minAreaRect(contour)
        if min(w, h) < 4 or min(w, h) < 0.55 * max(w, h) or area < 0.68 * w * h:
            continue
        boxes.append(cv2.boundingRect(contour))
    return sorted(boxes)


def decode(jpeg):
    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError("Could not decode the Nikon JPEG.")
    return frame


@contextmanager
def source(video):
    if video:
        cap = cv2.VideoCapture(str(video))
        try:
            if not cap.isOpened():
                raise ValueError(f"Could not open video: {video}")
            yield lambda: cap.read()[1]
        finally:
            cap.release()
        return

    marker = RUNS / "active.txt"
    if marker.exists():
        run_name = marker.read_text().strip()
        latest = RUNS / run_name / "latest.jpg"
        last_stamp = 0

        def read_recorder():
            nonlocal last_stamp
            if not marker.exists() or marker.read_text().strip() != run_name:
                raise RuntimeError("Z5 recording ended.")
            try:
                stamp = latest.stat().st_mtime_ns
                if time.time_ns() - stamp > 3_000_000_000:
                    raise RuntimeError("No fresh frames from the active recorder.")
                if stamp != last_stamp:
                    frame = decode(latest.read_bytes())
                    last_stamp = stamp
                    return frame
            except FileNotFoundError:
                pass
            return None

        print("Reading the active Z5 recorder.", flush=True)
        yield read_recorder
        return

    from nikon_wpd import END_LIVE_VIEW, NO_DATA, START_LIVE_VIEW, Nikon
    with exclusive_camera():
        cam = Nikon()
        try:
            cam.request(NO_DATA, START_LIVE_VIEW)
            try:
                time.sleep(0.45)
                yield lambda: decode(cam.jpeg())
            finally:
                cam.request(NO_DATA, END_LIVE_VIEW)
        finally:
            cam.device.Close()


def run(video):
    ref = None
    with source(video) as read:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        try:
            while True:
                start = time.monotonic()
                frame = read()
                if frame is None and video:
                    break
                if frame is not None:
                    view = frame.copy()
                    boxes = detect(frame, ref) if ref else []
                    for x, y, w, h in boxes:
                        center = (x + w//2, y + h//2)
                        cv2.rectangle(view, (x, y), (x+w-1, y+h-1), (0, 255, 0), 2)
                        cv2.drawMarker(view, center, (0, 255, 0), cv2.MARKER_CROSS, 9)
                        cv2.putText(view, str(center), (x, max(14, y-4)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
                    status = f"{len(boxes)} candidate(s)" if ref else "Press C and box one cube"
                    cv2.putText(view, status + "   C: sample   Q: quit", (10, 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
                    cv2.putText(view, status + "   C: sample   Q: quit", (10, 22),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
                    cv2.imshow(WINDOW, view)
                wait = max(1, round(1000 * (PERIOD - (time.monotonic() - start))))
                key = cv2.waitKey(wait) & 0xff
                if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key in (ord("c"), ord("C")) and frame is not None:
                    box = cv2.selectROI(WINDOW, frame, showCrosshair=True, fromCenter=False)
                    if box[2] and box[3]:
                        try:
                            ref = Reference.from_box(frame, box)
                        except ValueError as exc:
                            print(exc, flush=True)
        finally:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", type=Path, help="Replay a recorded video instead of opening the Z5.")
    try:
        run(parser.parse_args().video)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError, ValueError, cv2.error) as exc:
        raise SystemExit(str(exc))
