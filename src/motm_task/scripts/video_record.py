#!/usr/bin/env python3
"""Record Gazebo camera sensor images (headless, gz-transport; NOT a desktop capture) to lossless-ish intermediate videos.
   usage: video_record.py <outdir> <stop_file> [topic=name ...]      default topics: /video/chase /video/side /video/grasp
   Every image carries its SIM-time stamp; frame n = round(stamp * fps). Gaps (dropped images) are filled with the previous frame and counted.
   Output: <outdir>/<name>.mkv (H.264, crf 10 - intermediate, kept OUT of git) + <outdir>/<name>.json {first_frame, n_frames, gaps, fps}."""
import json, os, subprocess, sys, threading, time
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image

FPS = 30


class Cam:
    def __init__(self, name, topic, outdir):
        self.name, self.topic, self.outdir = name, topic, outdir
        self.proc = None; self.first = None; self.last = None; self.gaps = 0; self.n = 0; self.prev = None; self.lock = threading.Lock()

    def cb(self, msg):
        with self.lock:
            idx = int(round((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9) * FPS))
            if self.proc is None:
                self.proc = subprocess.Popen(
                    ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{msg.width}x{msg.height}', '-r', str(FPS),
                     '-i', '-', '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '10', '-pix_fmt', 'yuv420p', os.path.join(self.outdir, self.name + '.mkv')],
                    stdin=subprocess.PIPE)
                self.first = idx; self.last = idx - 1
            if idx <= self.last:
                return                                    # duplicate stamp
            while self.last + 1 < idx and self.prev is not None:   # fill gaps
                self.proc.stdin.write(self.prev); self.last += 1; self.n += 1; self.gaps += 1
            self.prev = bytes(msg.data); self.proc.stdin.write(self.prev); self.last = idx; self.n += 1

    def close(self):
        with self.lock:
            if self.proc:
                self.proc.stdin.close(); self.proc.wait()
            json.dump({'first_frame': self.first, 'n_frames': self.n, 'gaps': self.gaps, 'fps': FPS}, open(os.path.join(self.outdir, self.name + '.json'), 'w'))
        print(f'{self.name}: {self.n} frames from sim t={None if self.first is None else self.first / FPS:.3f} s, gaps filled: {self.gaps}', flush=True)


def main():
    outdir, stop = sys.argv[1], sys.argv[2]
    os.makedirs(outdir, exist_ok=True)
    topics = dict(a.split('=') for a in sys.argv[3:]) or {'chase': '/video/chase', 'side': '/video/side', 'grasp': '/video/grasp'}
    node = Node(); cams = []
    for name, topic in topics.items():
        c = Cam(name, topic, outdir); cams.append(c)
        if not node.subscribe(Image, topic, c.cb):
            print('subscribe failed', topic, flush=True)
    print('recording', topics, flush=True)
    while not os.path.exists(stop):
        time.sleep(0.5)
    time.sleep(1.0)
    for c in cams:
        c.close()


main()
