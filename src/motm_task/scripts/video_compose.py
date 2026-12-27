#!/usr/bin/env python3
"""Compose the final videos from the intermediate camera recordings + the episode's state stream (overlays are drawn from the recorded states).
   usage: video_compose.py --rec <recdir> --stream <streams.csv> --meta <run.json.meta> --t0 <sim time of k=0> --ctrl "K3 QP" --vf 0.3
                           --out <file.mp4> [--layout main|full:<cam>] [--t-from s --t-to s]
   layout main[:cam] : one camera (default chase) 1920x1080 with the other two as insets (640x360, right column)
   layout full:<cam> : one camera at full size.   Overlay: controller, vF, phase, t, grasp error at the decision (Turkish labels).
   H.264 (libx264 -preset veryfast), 30 fps, sim-time playback (1 frame = 1/30 s of simulated time)."""
import argparse, csv, json, os, subprocess
import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont

PH = ['IDLE', 'APPROACH', 'REACH', 'GRASP', 'CARRY', 'PLACE', 'DONE', 'FAIL']
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def main():
    a = argparse.ArgumentParser()
    for k in ('rec', 'stream', 'meta', 'ctrl', 'out'): a.add_argument('--' + k, required=True)
    a.add_argument('--t0', type=float, required=True); a.add_argument('--vf', type=float, required=True)
    a.add_argument('--layout', default='main'); a.add_argument('--t-from', type=float, default=None); a.add_argument('--t-to', type=float, default=None)
    a.add_argument('--note', default='')
    A = a.parse_args()
    rows = list(csv.DictReader(open(A.stream)))
    ts = np.array([float(r['t']) for r in rows]); ph = np.array([int(float(r['phase'])) for r in rows])
    meta = json.load(open(A.meta)); ev = [e for e in meta.get('events', []) if e.get('event') == 'grasp']
    cams = {}
    for n in ('chase', 'side', 'grasp'):
        p = os.path.join(A.rec, n + '.json')
        if os.path.exists(p): cams[n] = (cv2.VideoCapture(os.path.join(A.rec, n + '.mkv')), json.load(open(p)))
    parts = A.layout.split(':')
    main_cam = parts[1] if len(parts) > 1 else 'chase'
    insets = [c for c in (('grasp', 'side', 'chase') if main_cam == 'chase' else ('chase', 'side', 'grasp')) if c != main_cam][:2]
    ep = lambda cam, i: (cams[cam][1]['first_frame'] + i) / 30.0 - A.t0      # episode time of frame i
    n_total = min(c[1]['n_frames'] for c in cams.values())
    i0 = 0; i1 = n_total
    if A.t_from is not None: i0 = max(0, int(round((A.t_from + A.t0) * 30 - cams[main_cam][1]['first_frame'])))
    if A.t_to is not None: i1 = min(n_total, int(round((A.t_to + A.t0) * 30 - cams[main_cam][1]['first_frame'])))
    font = ImageFont.truetype(FONT, 30); small = ImageFont.truetype(FONT, 24)
    ff = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '1920x1080', '-r', '30', '-i', '-',
                           '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', A.out], stdin=subprocess.PIPE)
    for n, (cap, info) in cams.items():                       # seek to i0 (sequential decode; recordings are short)
        for _ in range(i0): cap.grab()
    for i in range(i0, i1):
        fr = {}
        for n, (cap, info) in cams.items():
            ok, f = cap.read()
            fr[n] = cv2.cvtColor(f, cv2.COLOR_BGR2RGB) if ok else None
        base = fr[main_cam]
        if base is None: break
        base = base.copy()
        if parts[0] == 'main':
            for j, n in enumerate(insets):
                if fr.get(n) is not None:
                    small_img = cv2.resize(fr[n], (640, 360), interpolation=cv2.INTER_AREA)
                    y0 = 1080 - 20 - 360 * (j + 1) - 20 * j; x0 = 1920 - 20 - 640
                    base[y0:y0 + 360, x0:x0 + 640] = small_img
                    cv2.rectangle(base, (x0 - 2, y0 - 2), (x0 + 642, y0 + 362), (255, 255, 255), 2)
        t = ep(main_cam, i)
        k = max(0, min(len(ts) - 1, int(np.searchsorted(ts, t, side='right') - 1))) if t >= 0 else 0
        phase = PH[ph[k]] if t >= 0 else 'IDLE'
        band = Image.fromarray(base[:110]); d = ImageDraw.Draw(band, 'RGBA')
        d.rectangle([0, 0, 1920, 110], fill=(0, 0, 0, 150))
        d.text((24, 12), f'Kontrolcü: {A.ctrl}    v_F = {A.vf:.2f} m/s    Faz: {phase}    t = {max(t, 0):5.2f} s', font=font, fill=(255, 255, 255))
        if ev and t >= ev[0].get('t_decision', 1e9):
            e = ev[0]; ok = e.get('success')
            txt = f"Kavrama kararı anındaki hata: {e['err_decision_mm']:.1f} mm  →  {'KABUL' if ok else 'RED'} (tolerans {e.get('tolerance_mm', 10):.0f} mm)"
            col = (140, 255, 140) if ok else (255, 120, 120)
        else:
            txt = 'Kavrama kararı anındaki hata: –'; col = (210, 210, 210)
        d.text((24, 60), txt, font=small, fill=col)
        if A.note: d.text((1000, 60), A.note, font=small, fill=(255, 220, 120))
        base[:110] = np.array(band)
        ff.stdin.write(base.tobytes())
    ff.stdin.close(); ff.wait()
    print('wrote', A.out, i1 - i0, 'frames')


main()
