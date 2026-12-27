# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 hemiize
# Turns a folder written by session_log into report.md: session_report.py <folder>. Works while the session is still running.
import collections, datetime, os, re, shutil, sys
import numpy as np

folder = sys.argv[1]
HANDS = {1: 'left', 2: 'right'}
STEAM_LOG = os.path.expandvars(r'%ProgramFiles(x86)%\Steam\logs\vrserver.txt')

def load(name, columns, keep=slice(None)):  # in pieces, an hour is over 1 GB of text
    parts, rest = [np.empty((0, len(range(columns)[keep]) if isinstance(keep, slice) else len(keep)))], b''
    with open(os.path.join(folder, name), 'rb') as f:
        while piece := f.read(1 << 24):
            lines, _, rest = (rest + piece).rpartition(b'\n')  # the last line may be half written
            parts.append(np.fromstring(lines.decode(), sep=' ').reshape(-1, columns)[:, keep])
    return np.concatenate(parts)

def rotate(q, v):  # q is x y z w
    t = 2 * np.cross(q[..., :3], v)
    return v + q[..., 3:] * t + np.cross(q[..., :3], t)

def matrix(q):
    return np.stack([rotate(q, np.broadcast_to(e, q[..., :3].shape)) for e in np.eye(3)], axis=-1)

def table(head, rows):
    return ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)] + ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows] + ['']

events = [l.rstrip('\n').split('\t') for l in open(os.path.join(folder, 'events.txt'), encoding='utf-8', errors='replace')]
events = [(float(e[0]), datetime.datetime.strptime(e[1], '%Y-%m-%d %H:%M:%S.%f'), e[2], e[3]) for e in events if len(e) == 4]
start = events[0][1] - datetime.timedelta(seconds=events[0][0])
clock = lambda t: (start + datetime.timedelta(seconds=float(t))).strftime('%H:%M:%S')

# both as: device, time, state, orientation, position, velocity
raw, shown, frames = load('recording-poses.txt', 17, [0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 14, 15, 16]), load('shown.txt', 13), load('frames.txt', 12)
first, last = raw[0, 1], raw[-1, 1]
out = [f'# VR session {start:%Y-%m-%d}, {clock(first)} to {clock(last)}', '']

# ---- frames
out += ['## Frames', '']
if len(frames):
    edges = np.arange(frames[0, 1], frames[-1, 1] + 300, 300)
    rows = []
    for a, b in [(frames[0, 1], frames[-1, 1] + 1)] + (list(zip(edges, edges[1:])) if len(edges) > 2 else []):
        f = frames[(frames[:, 1] >= a) & (frames[:, 1] < b)]
        if len(f) < 50: continue
        apart = np.diff(f[:, 1]); apart = apart[apart < 1]
        rows.append(['**whole session**' if not rows else clock(a), f'{1 / apart.mean():.1f}', f'{np.median(f[:, 5]):.1f} / {np.percentile(f[:, 5], 95):.1f}', f'{np.median(f[:, 7]):.2f}',
            f'{np.median(f[:, 10]):.1f} / {np.percentile(f[:, 10], 95):.1f}', f'{100 * np.mean(f[:, 2] > 1):.1f} %', int(f[:, 3].sum()), f'{1000 * apart.max():.0f} ms'])
    out += table(['From', 'Frames per second', 'GPU ms of the app, median / 95 %', 'GPU ms of SteamVR', 'Time between frames of the app, median / 95 %', 'Shown more than once', 'Dropped', 'Longest gap'], rows)
load_lines = [dict(p.split('=') for p in e[3].split() if '=' in p) for e in events if e[2] == 'load']
if load_lines:
    cpu = lambda k: np.median([float(l[k].split('/')[0]) for l in load_lines if k in l] or [np.nan])
    out += [f"CPU, median: {cpu('cpu'):.0f} % of the whole PC. Of one core: app {cpu('app'):.0f} %, Pimax's service {cpu('pi_server'):.0f} %, vrserver with the driver {cpu('vrserver'):.1f} %, this logger {cpu('logger'):.1f} %.", '']

# ---- where the shown poses are in Pimax's coordinates, from the headset, in pieces of 10 s
def device(data, d): return data[data[:, 0] == d][:, 1:]
R = {d: device(raw, d) for d in range(3)}
S = {d: device(shown, d) for d in range(3)}
del raw, shown
def at(d, t, column):  # nearest sample that Pimax reported
    i = np.clip(np.searchsorted(R[d][:, 0], t), 1, len(R[d]) - 1)
    i -= np.abs(R[d][i - 1, 0] - t) < np.abs(R[d][i, 0] - t)
    return R[d][i][:, column]
def quat(a): return a / np.linalg.norm(a, axis=1, keepdims=True)
Q, P, V = slice(2, 6), slice(6, 9), slice(9, 12)  # without the device column
frame = {}
h = S[0][S[0][:, 1] > 0]
good = np.linalg.norm(at(0, h[:, 0], Q), axis=1) > .5
h = h[good]
for piece in np.unique((h[:, 0] // 10).astype(int)):
    s = h[(h[:, 0] // 10).astype(int) == piece][::5]
    if len(s) < 20: continue
    turn = np.einsum('nij,nkj->nik', matrix(quat(s[:, Q])), matrix(quat(at(0, s[:, 0], Q))))
    u, _, v = np.linalg.svd(turn.mean(0)); M = u @ np.diag([1, 1, np.linalg.det(u @ v)]) @ v
    move = s[:, P] - at(0, s[:, 0], P) @ M.T
    frame[piece] = (M, np.median(move, 0), np.median(np.linalg.norm(move - np.median(move, 0), axis=1)))

def expected(d, t, offset):  # where SteamVR would show the pose if the driver changed nothing
    q, p = quat(at(d, t, Q)), at(d, t, P); e = np.full((len(t), 3), np.nan)
    for piece in np.unique((t // 10).astype(int)):
        if piece in frame: k = (t // 10).astype(int) == piece; e[k] = (p[k] + rotate(q[k], np.broadcast_to(offset, p[k].shape))) @ frame[piece][0].T + frame[piece][1]
    return e

# ---- controllers: every jump of Pimax's position, and how far off the shown one was at that time
out += ['## Controllers', '', 'A jump is a step of more than 5 cm in 2 ms steps of Pimax that its speed does not explain. "Pimax was off" is its size. "Shown off" is how far the controller in SteamVR was from the new place at that moment, so what the driver made of it.', '']
summary, jumps = [], []
for d, name in HANDS.items():
    r, s = R[d], S[d]
    if not len(s): continue
    s = s[s[:, 1] > 0]
    ok = np.linalg.norm(at(d, s[:, 0], Q), axis=1) > .5
    s = s[ok]
    if len(s) < 100: continue
    e = expected(d, s[:, 0], np.zeros(3)); quiet = (np.linalg.norm(s[:, V], axis=1) < .3) & ~np.isnan(e[:, 0]); s_quiet = s[quiet][::7]
    inverse = quat(s_quiet[:, Q]) * [-1, -1, -1, 1]
    # offset of the controller model: seen in the controller's own axes it is always the same
    local = rotate(inverse, s_quiet[:, P] - e[quiet][::7]); q_raw = quat(at(d, s_quiet[:, 0], Q))
    world = np.stack([frame[int(t // 10)][0] for t in s_quiet[:, 0]])
    fixed = np.einsum('nji,njk,nkl->nil', matrix(q_raw), world.transpose(0, 2, 1), matrix(quat(s_quiet[:, Q]))).mean(0)
    u, _, v = np.linalg.svd(fixed); offset = u @ v @ np.median(local, 0)
    e = expected(d, s[:, 0], offset); off = 1000 * np.linalg.norm(s[:, P] - e, axis=1); off_ok = off[~np.isnan(off)]
    step, dt = np.diff(r[:, P], axis=0), np.diff(r[:, 0])
    kink = np.linalg.norm(step - r[:-1, V] * dt[:, None], axis=1)
    both = (np.linalg.norm(r[1:, Q], axis=1) > .5) & (np.linalg.norm(r[:-1, Q], axis=1) > .5) & (dt < .05)
    found = []
    for i in np.flatnonzero((kink > .05) & both):
        if found and r[i, 0] - found[-1][0] < .1: continue
        j = np.searchsorted(s[:, 0], r[i + 1, 0]) + 1
        if j >= len(s) or np.isnan(off[j]): continue
        found.append((r[i, 0], d, 1000 * kink[i], off[j]))
    jumps += found
    size = np.array([f[2] for f in found]); left = np.array([f[3] for f in found])
    summary.append([name, f'{100 * np.mean(r[:, 1] == 3):.2f} %', f'{np.median(off_ok):.1f} / {np.percentile(off_ok, 95):.1f} mm', len(found)]
        + ([f'{np.median(size):.0f} / {size.mean():.0f} / {size.max():.0f} mm', f'{np.median(left):.0f} / {left.mean():.0f} / {left.max():.0f} mm', int(np.sum(left > size + 20))] if found else ['', '', '']))
out += table(['', 'Pimax says tracked', 'Shown apart from Pimax, median / 95 %', 'Jumps', 'Pimax was off, median / mean / max', 'Shown off, median / mean / max', 'More than 20 mm worse'], summary)
if frame: out += [f'The headset as shown fits Pimax to {1000 * np.median([f[2] for f in frame.values()]):.1f} mm, so smaller differences than that mean nothing.', '']
def slow(t): f = frames[np.abs(frames[:, 1] - t) < .5]; return len(f) and (f[:, 3].sum() > 0 or np.ptp(f[:, 1]) / max(1, len(f) - 1) > .05)
if jumps:
    out += ['### Largest jumps', ''] + table(['Clock', 'Hand', 'Pimax was off', 'Shown off', 'Frames were stuttering'], [[clock(t), HANDS[d], f'{a:.0f} mm', f'{b:.0f} mm', 'yes' if slow(t) else ''] for t, d, a, b in sorted(jumps, key=lambda j: -j[2])[:15]])

# ---- what happened
marks = [e for e in events if e[2] == 'marker']
if marks:
    out += ['## Markers', '', 'The 15 seconds before each one.', '']
    rows = []
    for t, c, _, _ in marks:
        near = [j for j in jumps if t - 15 <= j[0] <= t]; f = frames[(frames[:, 1] > t - 15) & (frames[:, 1] <= t)]
        gap = 1000 * np.diff(f[:, 1]).max() if len(f) > 1 else 0
        rows.append([f'{c:%H:%M:%S}', len(near), f'{max((j[3] for j in near), default=0):.0f} mm', int(f[:, 3].sum()), f'{gap:.0f} ms', '; '.join(e[3] for e in events if e[2] in ('pimax', 'steamvr') and t - 15 <= e[0] < t)])
    out += table(['Clock', 'Jumps', 'Largest shown off', 'Dropped frames', 'Longest gap', 'Events'], rows)
other = [e for e in events if e[2] not in ('load', 'marker')]
out += ['## Events', ''] + table(['Clock', 'From', ''], [[f'{e[1]:%H:%M:%S}', e[2], e[3]] for e in other[:200]])
if len(other) > 200: out += [f'{len(other) - 200} more in events.txt.', '']

# ---- the driver's own log
log = os.path.join(folder, 'vrserver.txt')
if os.path.exists(STEAM_LOG): shutil.copyfile(STEAM_LOG, log)
if os.path.exists(log):
    count, example = collections.Counter(), {}
    for line in open(log, encoding='utf-8', errors='replace'):
        m = re.match(r'\w+ (\w+ +\d+ \d{4} \d\d:\d\d:\d\d)\.\d+ \[\w+\] - CustomHeadsetOpenVR: (.*)', line)
        if not m or datetime.datetime.strptime(m[1], '%b %d %Y %H:%M:%S') < start: continue
        kind = re.sub(r'-?\d+(\.\d+)?', 'N', m[2]); count[kind] += 1; example[kind] = m[2]
    out += ['## Messages of the driver', ''] + (table(['Times', 'Last one'], [[n, example[k].replace('|', '/')] for k, n in count.most_common(25)]) if count else ['None.', ''])
open(os.path.join(folder, 'report.md'), 'w', encoding='utf-8').write('\n'.join(out))
print('\n'.join(out))
