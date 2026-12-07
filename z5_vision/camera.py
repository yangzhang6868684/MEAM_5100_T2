"""Local Nikon Z 5 capture and evidence tools. See README.md for examples."""
import argparse
import csv
import hashlib
import io
import itertools
import json
import math
import msvcrt
import os
import statistics
import time
from contextlib import contextmanager
from datetime import datetime, timezone
from fractions import Fraction
from pathlib import Path

import av
import psutil
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "runs"
MILLISECOND = Fraction(1, 1000)


def stamp(ns=None):
    if ns is None:
        ns = time.time_ns()
    return datetime.fromtimestamp(ns // 10**9, timezone.utc).strftime("%Y%m%dT%H%M%S") + f"{ns % 10**9 // 1000:06d}Z"


def replace(path, data, ns=None):
    tmp = path.with_suffix(".tmp")
    tmp.write_bytes(data)
    if ns is not None:
        os.utime(tmp, ns=(ns, ns))
    # Windows readers briefly hold the previous file without delete sharing.
    for attempt in range(40):
        try:
            tmp.replace(path)
            return
        except PermissionError:
            if attempt == 39:
                raise
            time.sleep(.005)


@contextmanager
def exclusive_camera():
    RUNS.mkdir(exist_ok=True)
    with (RUNS / "camera.lock").open("a+b") as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            raise SystemExit("Acquisition already running. Use capture, preview or stop.")
        yield


def active_run():
    marker = RUNS / "active.txt"
    if not marker.exists():
        raise SystemExit("No acquisition running. Start one with the start command.")
    return RUNS / marker.read_text().strip()


def acquire(args):
    from nikon_wpd import Nikon, NO_DATA, START_LIVE_VIEW, END_LIVE_VIEW

    with exclusive_camera():
        run = RUNS / stamp()
        run.mkdir()
        (run / "samples").mkdir()
        marker = RUNS / "active.txt"
        marker.unlink(missing_ok=True)
        cam = Nikon()
        try:
            cam.request(NO_DATA, START_LIVE_VIEW)
            try:
                replace(marker, run.name.encode())
                print(run, flush=True)
                record_frames(cam, run, args)
            finally:
                marker.unlink(missing_ok=True)
                cam.request(NO_DATA, END_LIVE_VIEW)
        finally:
            cam.device.Close()


def record_frames(cam, run, args):
    started = time.perf_counter()
    time.sleep(.45)
    clock = time.perf_counter
    proc = psutil.Process()
    cpu0 = sum(proc.cpu_times()[:2])
    prev_digest = None
    next_sample = 0
    count = duplicates = 0
    peak_rss = 0
    first_arrival = last_arrival = None
    next_frame = clock()
    # Bound latency statistics storage for open-ended runs. Full data is in CSV.
    delays_sample = []
    first_frame_ms = None
    previous_pts = -1
    with av.open(str(run / "video.mkv"), "w") as movie, (run / "frames.csv").open("w", newline="") as log:
        rows = csv.writer(log)
        rows.writerow(["index","arrival_utc","pts_ms","request_ms","same_as_previous","rss_bytes"])
        try:
            while not (run / "stop").exists():
                begin = clock()
                if first_arrival is not None and args.seconds and begin - first_arrival >= args.seconds:
                    break
                jpeg = cam.jpeg()
                last_arrival = clock()
                utc_ns = time.time_ns()
                cost_ms = (last_arrival - begin) * 1000
                if first_arrival is None:
                    first_arrival = last_arrival
                    first_frame_ms = (last_arrival - started) * 1000
                    with Image.open(io.BytesIO(jpeg)) as frame:
                        width, height = frame.size
                    stream = movie.add_mux_stream("mjpeg", rate=Fraction(str(args.fps)),
                                                  width=width, height=height, time_base=MILLISECOND)
                elapsed = last_arrival - first_arrival
                pts = max(previous_pts + 1, round(elapsed * 1000))
                packet = av.Packet(jpeg)
                packet.stream = stream
                packet.time_base = MILLISECOND
                packet.pts = packet.dts = pts
                movie.mux(packet)
                previous_pts = pts
                replace(run / "latest.jpg", jpeg, utc_ns)
                if args.sample and elapsed >= next_sample:
                    (run / "samples" / (stamp(utc_ns) + ".jpg")).write_bytes(jpeg)
                    next_sample = (int(elapsed / args.sample) + 1) * args.sample
                digest = hashlib.sha256(jpeg).digest()
                same = digest == prev_digest
                prev_digest = digest
                duplicates += same
                count += 1
                rss = proc.memory_info().rss
                peak_rss = max(rss, peak_rss)
                rows.writerow([count, stamp(utc_ns), pts, round(cost_ms,3), int(same), rss])
                if count <= 10000:
                    delays_sample.append(cost_ms)
                if count % 15 == 0:
                    log.flush()
                next_frame = max(next_frame + 1 / args.fps, clock())
                time.sleep(max(0, next_frame - clock()))
        except KeyboardInterrupt:
            pass
        finally:
            if count:
                span = last_arrival - first_arrival
                stats = dict(frames=count, width=width, height=height, first_to_last_s=span,
                             fps=(count-1)/span if span else None,
                             exact_jpeg_repeat_pairs=duplicates, adjacent_pairs=count-1,
                             first_jpeg_after_live_view_start_ms=first_frame_ms,
                             request_ms_median=statistics.median(delays_sample),
                             request_ms_p95=sorted(delays_sample)[math.ceil(.95*len(delays_sample))-1],
                             request_statistics_frames=len(delays_sample),
                             peak_sampled_rss_mib=peak_rss / 2**20,
                             capture_cpu_percent_one_core=100*(sum(proc.cpu_times()[:2])-cpu0)/(clock()-started))
                (run / "metrics.json").write_text(json.dumps(stats, indent=2))
                print(json.dumps(stats), flush=True)


def capture():
    run = active_run()
    requested = time.time_ns()
    deadline = time.perf_counter() + 5
    while time.perf_counter() < deadline:
        try:
            with (run / "latest.jpg").open("rb") as f:
                arrived = os.fstat(f.fileno()).st_mtime_ns
                if arrived >= requested:
                    path = run / ("capture_" + stamp(arrived) + ".jpg")
                    path.write_bytes(f.read())
                    print(path)
                    return
        except FileNotFoundError:
            pass
        time.sleep(.015)
    raise SystemExit("Timed out waiting for a newly received Nikon frame.")


def preview(seconds):
    import tkinter as tk
    from PIL import ImageTk
    run = active_run()
    window = tk.Tk()
    window.title("Nikon Z 5 live view")
    label = tk.Label(window)
    label.pack()

    def refresh():
        if not (RUNS / "active.txt").exists() or active_run() != run:
            window.destroy()
            return
        try:
            with Image.open(run / "latest.jpg") as current:
                label.photo = ImageTk.PhotoImage(current)
            label.configure(image=label.photo)
        except FileNotFoundError:
            pass
        window.after(100, refresh)

    window.after(0, refresh)
    if seconds:
        window.after(round(seconds*1000), window.destroy)
    window.mainloop()


def extract(args):
    if args.end <= args.begin:
        raise SystemExit("--end must exceed --begin.")
    args.out.mkdir(parents=True, exist_ok=True)
    due = args.begin
    written = 0
    with av.open(str(args.video)) as movie:
        stream = movie.streams.video[0]
        movie.seek(int(args.begin / stream.time_base), stream=stream)
        for frame in movie.decode(stream):
            at = float(frame.pts * frame.time_base)
            if at >= args.end:
                break
            if at + 1e-8 >= due:
                output = args.out / f"t_{round(at*1000):012d}ms.jpg"
                frame.to_image().save(output, quality=95)
                written += 1
                due = args.begin+(int((at-args.begin+1e-8)/args.every)+1)*args.every
    if not written:
        raise SystemExit("No frames in the requested interval.")
    print(f"{written} images in {args.out.resolve()}")


def sheet(args):
    images = sorted(itertools.chain.from_iterable(
        sorted(p.glob("*.jpg")) if p.is_dir() else [p] for p in args.images))
    if not images:
        raise SystemExit("No JPEGs found.")
    if len(images) > args.limit:
        images = [images[round(i*(len(images)-1)/(args.limit-1))] for i in range(args.limit)]
    cols = min(3,len(images))
    with Image.open(images[0]) as first:
        height = min(240, round(320 * first.height / first.width))
    row_height = height + 28
    canvas = Image.new("RGB",(cols*320, math.ceil(len(images)/cols)*row_height),"white")
    draw = ImageDraw.Draw(canvas)
    for i, path in enumerate(images):
        with Image.open(path) as im:
            im.thumbnail((320,height))
            x, y = i % cols * 320, i // cols * row_height
            canvas.paste(im,(x,y))
            label = path.stem.removeprefix("capture_").removeprefix("observation_")
            try:
                when = datetime.strptime(label, "%Y%m%dT%H%M%S%fZ")
                label = when.strftime("%Y-%m-%d  %H:%M:%S.%f")[:-3] + " UTC"
            except ValueError:
                label = path.stem
            draw.text((x+6,y+height+6),label,fill="black")
    canvas.save(args.out, quality=93)
    print(args.out.resolve())


def number(value):
    n = float(value)
    if not math.isfinite(n) or n < 0:
        raise argparse.ArgumentTypeError("Expected a finite nonnegative number.")
    return n


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(dest="cmd", required=True)
    start = cmd.add_parser("start", help="Record locally until stopped or duration expires.")
    start.add_argument("--seconds", type=number, default=0)
    start.add_argument("--fps", type=number, default=15)
    start.add_argument("--sample", type=number, default=2, help="Interval in seconds. Zero disables samples.")
    cmd.add_parser("stop")
    cmd.add_parser("capture")
    live = cmd.add_parser("preview")
    live.add_argument("--seconds", type=number, default=0)
    ext = cmd.add_parser("extract")
    ext.add_argument("video", type=Path)
    ext.add_argument("--begin", type=number, required=True)
    ext.add_argument("--end", type=number, required=True)
    ext.add_argument("--every", type=number, default=1)
    ext.add_argument("--out", type=Path, required=True)
    contact = cmd.add_parser("sheet", help="Chronological comparison by sortable filename.")
    contact.add_argument("images", type=Path, nargs="+")
    contact.add_argument("--out", type=Path, required=True)
    contact.add_argument("--limit", type=int, default=12)
    args = parser.parse_args()
    if args.cmd == "start":
        if not 0 < args.fps <= 60:
            parser.error("--fps must be above zero and at most 60")
        acquire(args)
    elif args.cmd == "stop":
        (active_run() / "stop").touch()
    elif args.cmd == "capture":
        capture()
    elif args.cmd == "preview":
        preview(args.seconds)
    elif args.cmd == "extract":
        if not args.every:
            parser.error("--every must exceed zero")
        extract(args)
    else:
        if not 2 <= args.limit <= 100:
            parser.error("--limit must be between 2 and 100")
        sheet(args)

