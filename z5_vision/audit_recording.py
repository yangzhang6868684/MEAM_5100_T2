"""Verify that every recorded frame decodes and matches its logged arrival time."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path

import av
from PIL import Image


def audit(run):
    movie_path = run / "video.mkv"
    with (run / "frames.csv").open(newline="") as file:
        log = list(csv.DictReader(file))
    if len(log) < 2:
        raise ValueError("At least two frames are needed for a rate measurement.")

    previous = None
    repeats = 0
    count = 0
    dimensions = set()
    with av.open(str(movie_path)) as movie:
        for packet in movie.demux(video=0):
            if packet.pts is None:
                continue
            millis = round(packet.pts * packet.time_base * 1000)
            if count >= len(log) or millis != int(log[count]["pts_ms"]):
                raise ValueError(f"Video and log disagree at packet {count + 1}")
            with Image.open(io.BytesIO(bytes(packet))) as frame:
                dimensions.add(frame.size)
                digest = hashlib.sha256(frame.convert("RGB").tobytes()).digest()
            repeats += digest == previous
            previous = digest
            count += 1
    if count != len(log):
        raise ValueError(f"Decoded {count} packets for {len(log)} log entries")
    gaps = [int(b["pts_ms"]) - int(a["pts_ms"]) for a,b in zip(log,log[1:])]
    if min(gaps) <= 0:
        raise ValueError("Non-increasing presentation times")
    span = sum(gaps) / 1000
    return dict(decoded_frames=count, all_timestamps_match=True, resolutions=sorted(dimensions),
                equal_adjacent_rgb_pairs=repeats, adjacent_pairs=count-1,
                equal_adjacent_rgb_percent=100*repeats/(count-1),
                different_adjacent_rgb_per_second=(count-1-repeats)/span,
                gap_ms_p95=sorted(gaps)[math.ceil(len(gaps)*.95)-1], gap_ms_max=max(gaps),
                video_bytes=movie_path.stat().st_size,
                video_mib_per_min=movie_path.stat().st_size/2**20/span*60)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run), indent=2))
