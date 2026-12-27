# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 hemiize
"""Fits the weights of PoseFilter to a logged session and writes PoseFilterWeights.h.

    python fit_filter.py <session folder> [<header to write>]

The session comes from session_log.cmd and should have a few hours. Needs numpy and scipy, about 12 GB of memory and 10 minutes.

Pimax's pose is what the motion sensors say plus corrections by the cameras. Smoothing the corrections over 0.04 s in both
directions, which only works afterwards, gives a path without jitter and without lag. The filter should show where the device
is on that path 12 to 60 ms later, knowing only what came before. Its result is a sum of differences to earlier samples, so the
best weights are a least squares problem. Two errors count: the distance to the path, and how much that distance changes from
one frame to the next, which is the jitter. Large changes count more than their share.

Errors alone would favour a filter that trails behind the movement, because holding back is a safe guess. So the part of the
error that points along the movement counts extra. The controllers also get some made up movement that is even and smooth, like
waving, which is rare in normal use and otherwise ends up worse than without the filter.

For the controllers a small neural network then learns how to change these weights by how the last moments went, see AskNetwork()
in PoseFilter.h. It is trained on what the weights leave over, with the same goals and one more: shaking, which is how much the
change of the error differs from the one a frame earlier. For the headset it gains nothing.

The delays have to be right, or speeding up looks like a correction. They are how much older the velocities are than the pose,
the slope of what the velocities don't explain over the change of the velocity.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

HERE = Path(__file__).resolve().parent
STEP = 0.002  # seconds between two rows
FRAME = 7  # rows, about 72 Hz
AHEAD = np.array([0.012, 0.024, 0.036, 0.048, 0.060])  # seconds, SteamVR asks for about this
AHEAD_UNIT = 0.04
SMOOTH = 0.04
HOLD_TIME = 0.035  # like PoseFilters::holdTime

POSE_ROW = np.dtype([("time", "f8"), ("devices", "f4", (3, 14))])
INPUT_ROW = np.dtype([("position", "f4", 3), ("orientation", "f4", 4), ("velocity", "f4", 3), ("turn", "f4", 3), ("jump", "f4", 3),
                      ("usable", "f4"), ("flags", "f4")])

HEAD_LAGS = [2, 4, 8, 16, 30, 54], [2, 4, 8, 18, 36, 70]  # ms, of the corrections and of the velocity
HAND_LAGS = [2, 4, 8, 12, 18, 30, 48, 76, 120, 190, 300], [2, 4, 8, 14, 24, 40, 70, 120]

# speeds: where the sets of weights belong. calm: how much jitter counts at each of them. large: changes of the error of this
# size, in usual errors, start to count more. usual: the usual error at some speeds, in units of 1 / scale. held: the size of
# corrections from which on they are kept back and by how much it grows with the speed, like usual and usualTime in
# PoseFilters::Limits. prompt: how much trailing behind counts at each speed. even: the share of made up movement. network: calm
# and prompt are factors on the ones above, steady is one on calm for how much shaking counts. The rest is the same for the
# network, and the scales are what its inputs are divided by.
PARTS = {
    "headPosition": dict(devices=["head"], turning=False, delay=0.002, lags=HEAD_LAGS, scale=1000, held=0.01, large=2.5,
                         speeds=[0.006, 0.02, 0.05, 0.12, 0.3, 0.8], calm=[4, 4, 3, 2, 1.3, 1], prompt=[3, 3, 3, 3, 3, 3], even=0,
                         usual=([0, 0.02, 0.05, 0.15, 0.4, 1], [0.12, 0.15, 0.25, 0.4, 0.7, 1.2]),
                         comment="The position of the headset, in meters."),
    "headRotation": dict(devices=["head"], turning=True, delay=0.0069, lags=HEAD_LAGS, scale=57.3, held=0.02, large=8,
                         speeds=[0.03, 0.1, 0.3, 0.8, 2, 5], calm=[5, 5, 4, 2.5, 1.5, 1], prompt=[1, 2, 4, 5, 5, 5], even=0,
                         usual=([0, 0.05, 0.15, 0.5, 1.5, 4], [0.03, 0.04, 0.08, 0.15, 0.3, 0.6]),
                         comment="Its orientation, in radians."),
    "handPosition": dict(devices=["left", "right"], turning=False, delay=0.011, lags=HAND_LAGS, scale=1000, held=0.004, held_time=0.01, large=2,
                         speeds=[0.012, 0.03, 0.07, 0.16, 0.4, 1, 2.5], calm=[42, 34, 24, 18, 12, 8, 7],
                         prompt=[0.3, 0.3, 2, 5, 5, 2.5, 1], even=0.06,
                         network=dict(calm=[0.1, 0.1, 0.1, 0.1, 0.157, 0.251, 0.251], steady=[0.1, 0.1, 0.1, 0.1, 0.157, 0.251, 0.251],
                                      prompt=[0.15, 0.15, 0.15, 0.15, 0.24, 0.375, 0.375], large=2, even=0.05, speed_scale=0.5, correction_scale=0.003),
                         usual=([0, 0.02, 0.05, 0.15, 0.4, 1, 3], [1.2, 1.3, 1.8, 2.8, 3.6, 4.5, 8]),
                         comment="The position of a controller."),
    "handRotation": dict(devices=["left", "right"], turning=True, delay=0.0105, lags=HAND_LAGS, scale=57.3, held=0.02, large=2,
                         speeds=[0.03, 0.1, 0.3, 0.8, 2, 5, 12], calm=[36, 36, 30, 18, 8, 4, 2],
                         prompt=[0.3, 2, 5, 6, 6, 5, 3], even=0.2,
                         network=dict(calm=[0.15, 0.15, 0.15, 0.15, 0.183, 0.225, 0.225], steady=[0.08, 0.08, 0.08, 0.08, 0.098, 0.12, 0.12],
                                      prompt=[0.28, 0.28, 0.28, 0.28, 0.34, 0.42, 0.42], large=4, even=0.4, speed_scale=2, correction_scale=0.01),
                         usual=([0, 0.05, 0.15, 0.5, 1.5, 4, 10], [0.1, 0.12, 0.2, 0.4, 0.7, 1.2, 2]),
                         comment="Its orientation."),
}


# Quaternions are x, y, z, w.
def multiply(a, b):
    x, y, z, w = a.T
    X, Y, Z, W = b.T
    return np.column_stack([w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W,
                            w * W - x * X - y * Y - z * Z])


def inverse(q):
    return q * np.array([-1, -1, -1, 1.0])


def to_vector(q):
    q = q * np.where(q[:, 3:] < 0, -1, 1)
    sine = np.linalg.norm(q[:, :3], axis=1)
    return q[:, :3] * np.where(sine > 1e-9, 2 * np.arctan2(sine, q[:, 3]) / np.maximum(sine, 1e-12), 2)[:, None]


def from_vector(v):
    angle = np.linalg.norm(v, axis=1)
    return np.column_stack([v * np.where(angle > 1e-9, np.sin(angle / 2) / np.maximum(angle, 1e-12), 0.5)[:, None],
                            np.cos(angle / 2)])


def rotate(q, v):
    axis = q[:, :3]
    t = 2 * np.cross(axis, v)
    return v + q[:, 3:4] * t + np.cross(axis, t)


def smooth(x, seconds):
    """Close to a bell curve: three moving averages."""
    width = max(1, round(seconds / STEP))
    n = len(x)
    start, end = np.clip(np.arange(n) - width, 0, n), np.clip(np.arange(n) + width + 1, 0, n)
    for _ in range(3):
        total = np.concatenate([np.zeros((1, x.shape[1])), np.cumsum(x, 0)])
        x = (total[end] - total[start]) / (end - start)[:, None]
    return x


def near(bad, rows=60):
    total = np.concatenate([[0], np.cumsum(bad)])
    n = len(bad)
    return total[np.clip(np.arange(n) + rows, 0, n)] - total[np.clip(np.arange(n) - rows, 0, n)] > 0


def recent_highest(speed, memory=0.1):
    result = np.empty_like(speed)
    keep, highest = np.exp(-STEP / memory), 0.0
    for i, s in enumerate(speed.tolist()):
        highest = max(s, highest * keep)
        result[i] = highest
    return result


class Part:
    """The position or the orientation of one device."""

    def __init__(self, time, raw, turning, delay, lags, scale, held, large, speeds, calm, prompt, usual,
                 held_time=0, made_up=False, **_):
        self.turning, self.scale, self.large, self.usual = turning, scale, large, usual
        self.calm, self.prompt = calm, [0] * len(speeds) if made_up else prompt
        self.lags = [[lag // 2 for lag in some] for some in lags]
        self.knots = np.log(speeds)
        position, orientation, velocity = (raw[k].astype("f8") for k in ("position", "orientation", "turn" if turning else "velocity"))
        orientation[raw["flags"] < 0] = [0, 0, 0, 1]
        dt = np.diff(time, prepend=time[0] - STEP)[:, None]
        expected = (velocity[1:] + velocity[:-1]) / 2 * dt[1:] + np.diff(velocity, axis=0) * delay
        steps = np.zeros_like(position)
        flags = raw["flags"].astype(int)
        lost = (raw["flags"] < 0) | ((flags & 3) != 3) | (dt[:, 0] > 0.01)
        if turning:
            body = np.zeros_like(position)
            body[1:] = to_vector(multiply(inverse(orientation[:-1]), orientation[1:])) - expected
            steps = rotate(orientation, body)
            jumped = ((flags & 8) > 0) | (np.linalg.norm(steps, axis=1) > 0.05)
            steps[jumped] = 0
            unusable = near(lost | jumped) | (raw["usable"] < 1)
        else:
            jump = raw["jump"].astype("f8")
            steps[1:] = np.diff(position, axis=0) - expected - jump[1:]
            unusable = near(lost | (np.linalg.norm(jump, axis=1) > 0) | (np.linalg.norm(steps, axis=1) > 0.03))
        steps[lost] = 0
        corrected = np.cumsum(steps, 0)
        ahead = smooth(corrected, SMOOTH) - corrected
        self.pose = orientation if turning else position
        self.path = multiply(from_vector(ahead), orientation) if turning else position + ahead
        self.velocity, self.orientation = velocity, orientation
        self.speed = np.linalg.norm(velocity, axis=1)
        self.recent = recent_highest(self.speed)

        shown = (1 / (1 + (np.linalg.norm(steps, axis=1) / (held + held_time * self.recent)) ** 2))[:, None]
        self.corrected = np.cumsum(steps * shown, 0)
        pull = 2 / HOLD_TIME
        keep = np.exp(-pull * STEP)
        self.held = -lfilter([1, (pull * STEP - 1) * keep], [1, -2 * keep, keep * keep], steps * (1 - shown), axis=0)

        rows = np.arange(700, len(time) - 100, FRAME)
        usable = ~unusable
        if made_up:
            usable[:], usable[-400:] = True, False
        self.all_rows = rows[usable[rows] & usable[rows - FRAME] & usable[rows - 150]]
        self.rows = self.all_rows[(self.all_rows - 700) % (FRAME * 2) == 0]

    def sets(self, rows):
        """How much each set of weights counts."""
        x = np.clip(np.log(np.maximum(self.recent[rows], 1e-5)), self.knots[0], self.knots[-1])
        k = np.clip(np.searchsorted(self.knots, x, side="right") - 1, 0, len(self.knots) - 2)
        share = (x - self.knots[k]) / (self.knots[k + 1] - self.knots[k])
        sets = np.zeros((len(rows), len(self.knots)), "f4")
        sets[np.arange(len(rows)), k] = 1 - share
        sets[np.arange(len(rows)), k + 1] = share
        return sets

    def plain_terms(self, rows):
        """What the weights are for: rows, axes, terms."""
        terms = [self.corrected[rows] - self.corrected[rows - lag] for lag in self.lags[0]]
        if self.turning:
            back = inverse(self.orientation[rows])
            terms = [rotate(back, term) for term in terms]
        terms += [(self.velocity[rows] - self.velocity[rows - lag]) * 0.01 for lag in self.lags[1]]
        terms = np.stack(terms + [self.velocity[rows] * 0.01], -1).astype("f4")
        return terms

    def terms(self, rows):
        """What the filter adds up: one row for each axis, one column for each weight."""
        terms = self.plain_terms(rows)
        return (terms[:, :, None, :] * self.sets(rows)[:, None, :, None]).reshape(len(rows) * 3, -1)

    def wanted(self, rows):
        """What is missing from the pose for each time in AHEAD."""
        held = rotate(inverse(self.orientation[rows]), self.held[rows]) if self.turning else self.held[rows]
        result = []
        for ahead in AHEAD:
            later = self.path[rows + round(ahead / STEP)]
            way = to_vector(multiply(inverse(self.pose[rows]), later)) if self.turning else later - self.pose[rows]
            result.append((way - self.velocity[rows] * ahead - held).reshape(-1))
        return np.stack(result, 1)

    def add_to(self, sums, weights):
        ahead = np.stack([np.ones(len(AHEAD)), AHEAD / AHEAD_UNIT], 1)
        for rows in np.array_split(self.rows, max(1, len(self.rows) // 50000)):
            usual = np.repeat(1 / np.interp(self.speed[rows], *self.usual), 3)[:, None].astype("f4")
            calm = np.interp(np.log(np.maximum(self.recent[rows], 1e-5)), self.knots, self.calm)
            calm = np.repeat(np.sqrt(calm), 3)[:, None].astype("f4")
            x, before = self.terms(rows) * usual, self.terms(rows - FRAME) * usual
            y, y_before = self.wanted(rows) * usual * self.scale, self.wanted(rows - FRAME) * usual * self.scale
            wrong = (np.abs(y) > 20).any(1) | (np.abs(y_before) > 20).any(1)
            change, y_change = x - before, y - y_before
            for values in (x, y, change, y_change):
                values[wrong] = 0
            if weights is not None:
                size = change @ (weights.T * self.scale) @ ahead.T - y_change
                size = np.sqrt((size.reshape(-1, 3, len(AHEAD)) ** 2).sum((1, 2)) / len(AHEAD))
                calm = calm * np.repeat(np.minimum(np.sqrt(0.5 + (size / self.large) ** 2), 6), 3)[:, None].astype("f4")
            change, y_change = change * calm, y_change * calm
            sums[0] += (x.T @ x).astype("f8") + (change.T @ change).astype("f8")
            sums[1] += (x.T @ y) + (change.T @ y_change)
        if any(self.prompt):
            self.add_trailing(sums)

    def add_trailing(self, sums):
        """The error along the true velocity 30 ms later."""
        count, sets = len(sums[0]), len(self.knots)
        x_sum, y_sum, square = np.zeros((sets, count)), np.zeros((sets, len(AHEAD))), np.zeros(sets)
        every = self.rows[::2]
        for rows in np.array_split(every, max(1, len(every) // 50000)):
            a, b = self.path[rows + 10], self.path[rows + 20]
            velocity = (to_vector(multiply(inverse(a), b)) if self.turning else b - a) / (10 * STEP)
            usual = 1 / np.interp(self.speed[rows], *self.usual)
            x, y, share = self.terms(rows), self.wanted(rows) * self.scale, self.sets(rows)
            share[(np.abs(y) * np.repeat(usual, 3)[:, None] > 20).reshape(-1, 3, len(AHEAD)).any((1, 2))] = 0
            for k in range(sets):
                weight = usual ** 2 * share[:, k]
                along = (velocity * weight[:, None]).reshape(-1)
                x_sum[k] += along @ x
                y_sum[k] += along @ y
                square[k] += ((velocity ** 2).sum(1) * weight).sum()
        for k in range(sets):
            if square[k] > 0:
                sums[0] += 2 * self.prompt[k] * np.outer(x_sum[k], x_sum[k]) / square[k]
                sums[1] += 2 * self.prompt[k] * np.outer(x_sum[k], y_sum[k]) / square[k]


def network_inputs(part, rows, speed_scale, correction_scale):
    """The same as in AskNetwork()."""
    size = lambda x: np.linalg.norm(x, axis=1)
    now = part.velocity[rows]
    before = lambda ms: part.velocity[rows - ms // 2]
    inputs = [np.log(size(before(ms)) / speed_scale + 0.04) for ms in (0, 20, 50, 120, 250)]
    inputs.append(np.log(part.recent[rows] / speed_scale + 0.04))
    inputs += [np.log(size(now - before(ms)) / speed_scale + 0.04) for ms in (8, 24, 60)]
    for a, b in ((0, 6), (6, 12), (12, 20), (20, 30), (30, 42), (42, 56), (0, 60), (60, 190)):
        inputs.append(np.log(size(part.corrected[rows - a // 2] - part.corrected[rows - b // 2]) / correction_scale + 0.1))
    for ms in (24, 60):
        change = now - before(ms)
        inputs.append((now * change).sum(1) / (size(now) * size(change) + 0.01 * speed_scale ** 2))
    return np.stack(inputs, 1).astype("f4")


def leftovers(parts, weights, settings, every_row):
    """What the network is trained on: for each sample and the two frames before the terms, the inputs and what the weights leave."""
    options = settings["network"]
    ahead = np.stack([np.ones(len(AHEAD)), AHEAD / AHEAD_UNIT], 1)
    result = []
    for part in parts:
        for rows in np.array_split(part.all_rows if every_row else part.rows, 8):
            sample = []
            for some in (rows, rows - FRAME, rows - 2 * FRAME):
                left = part.wanted(some) - part.terms(some) @ weights.T @ ahead.T
                sample += [part.plain_terms(some).transpose(0, 2, 1), network_inputs(part, some, options["speed_scale"], options["correction_scale"]),
                           (left * part.scale).reshape(-1, 3, len(AHEAD)).transpose(0, 2, 1).astype("f4")]
            a, b = part.path[rows + 10], part.path[rows + 20]
            velocity = (to_vector(multiply(inverse(a), b)) if part.turning else b - a) / (10 * STEP)
            usual = 1 / np.interp(part.speed[rows], *part.usual)
            sample += [velocity.astype("f4"), usual.astype("f4"), part.sets(rows)]
            fine = np.all([(np.abs(left) * usual[:, None, None] <= 20).all((1, 2)) for left in (sample[2], sample[5], sample[8])], axis=0)
            result.append([values[fine] for values in sample])
    return [np.concatenate(values) for values in zip(*result)]


def train(parts, even_parts, weights, settings, hidden=32, epochs=24, batch=4096):
    """A network with two layers that adds to the weights. Plain numpy, trained with Adam."""
    options = settings["network"]
    random = np.random.default_rng(0)
    data = leftovers(parts, weights, settings, True)
    data.append(np.ones(len(data[0]), "f4"))
    extra = leftovers(even_parts[:1], weights, settings, False)
    chosen = random.choice(len(extra[0]), int(len(data[0]) * 0.06))
    extra = [values[chosen] for values in extra] + [np.full(len(chosen), options["even"] / 0.06, "f4")]
    data = [np.concatenate(values) for values in zip(data, extra)]
    # each of the first three is for now, a frame before and two frames before
    terms, inputs, left, (velocity, usual, sets, count_as) = data[0:9:3], data[1:9:3], data[2:9:3], data[9:]
    del data, extra
    usual = (usual * np.sqrt(count_as)).astype("f4")
    calm = sets @ (np.array(settings["calm"]) * options["calm"]).astype("f4")
    steady = sets @ (np.array(settings["calm"]) * options["steady"]).astype("f4")
    prompt = (np.array(settings["prompt"]) * options["prompt"]).astype("f4")
    # Terms of about the same size are easier to learn.
    kinds = len(settings["lags"][0]), len(settings["lags"][1]) + 1
    size = np.repeat([options["correction_scale"], options["speed_scale"] * 0.01], kinds).astype("f4")
    for x in terms:
        x /= size[:, None]
    mean, scale = inputs[0].mean(0), 1 / (inputs[0].std(0) + 1e-3)
    inputs = [np.clip((x - mean) * scale, -4, 4) for x in inputs]

    count, amount = terms[0].shape[1], len(usual)
    layer = lambda a, b: (random.normal(size=(a, b)) / np.sqrt(a)).astype("f4")
    values = [layer(len(mean), hidden), np.zeros(hidden, "f4"), layer(hidden, hidden), np.zeros(hidden, "f4"),
              np.zeros((hidden, 2 * count), "f4"), np.zeros(2 * count, "f4")]
    first_moment, second_moment = [np.zeros_like(v) for v in values], [np.zeros_like(v) for v in values]
    ahead = np.stack([np.ones(len(AHEAD)), AHEAD / AHEAD_UNIT], 1).astype("f4")
    total, step = epochs * (amount // batch), 0
    for _ in range(epochs):
        order = random.permutation(amount)
        for start in range(0, total // epochs * batch, batch):
            some = np.sort(order[start:start + batch])
            x, t = np.concatenate([x[some] for x in inputs]), np.concatenate([t[some] for t in terms])
            one = np.tanh(x @ values[0] + values[1])
            two = np.tanh(one @ values[2] + values[3])
            change = (two @ values[4] + values[5]).reshape(-1, 2, count)
            error = np.einsum("ap,npx->nax", ahead, np.einsum("npk,nkx->npx", change, t, optimize=True))
            error -= np.concatenate([x[some] for x in left])
            error, before, earlier = np.split(error, 3)
            jitter, shaking = error - before, error - 2 * before + earlier

            square = (usual[some] ** 2)[:, None, None]

            def push(change, factor):
                large = np.sqrt((change ** 2).sum((1, 2)) / len(AHEAD)) * usual[some] / options["large"]
                return change * square * (factor[some] * np.minimum(0.5 + large ** 2, 36))[:, None, None]

            to_jitter, to_shaking = push(jitter, calm), push(shaking, steady)
            share = sets[some] * (usual[some] ** 2)[:, None]
            along = (share * (error.mean(1) * velocity[some]).sum(1)[:, None]).sum(0)
            along /= (share * (velocity[some] ** 2).sum(1)[:, None]).sum(0) + 1e-9
            trailing = (share * 2 * prompt * along).sum(1)[:, None] * velocity[some]
            slope = np.concatenate([error * square + to_jitter + to_shaking + trailing[:, None], -to_jitter - 2 * to_shaking, to_shaking])
            slope = (np.einsum("ap,nax->npx", ahead, slope) * (2 / batch)).astype("f4")

            to_change = np.einsum("npx,nkx->npk", slope, t, optimize=True).reshape(len(t), -1)
            to_two = (to_change @ values[4].T) * (1 - two * two)
            to_one = (to_two @ values[2].T) * (1 - one * one)
            slopes = [x.T @ to_one, to_one.sum(0), one.T @ to_two, to_two.sum(0), two.T @ to_change, to_change.sum(0)]
            limit = min(1, 20 / np.sqrt(sum((v ** 2).sum() for v in slopes)))
            step += 1
            rate = 0.003 * min(1, step / 200) * (1 + np.cos(np.pi * step / total)) / 2
            for value, slope, a, b in zip(values, slopes, first_moment, second_moment):
                a += 0.1 * (slope * limit - a)
                b += 0.001 * ((slope * limit) ** 2 - b)
                value -= (rate * (a / (1 - 0.9 ** step) / (np.sqrt(b / (1 - 0.999 ** step)) + 1e-8) + 1e-5 * value)).astype("f4")

    # Back to the units of the driver.
    units = np.repeat([1, 0.01], kinds) / size / settings["scale"]
    changes = values[4].reshape(hidden, 2, count) * units
    biases = values[5].reshape(2, count) * units
    changes[:, 1] /= AHEAD_UNIT
    biases[1] /= AHEAD_UNIT
    return [mean, scale, values[0].T, values[1], values[2].T, values[3], changes[:, 0].T, biases[0], changes[:, 1].T, biases[1]]


def write_network(name, network, settings):
    line = lambda values: "{ " + ", ".join("%.5g" % v for v in values) + " }"
    block = lambda values: line(values) if values.ndim == 1 else "{\n" + "".join("\t\t" + line(v) + ",\n" for v in values) + "\t}"
    options = settings["network"]
    return (f"inline constexpr PoseFilterNetwork<{len(network[0])}, {len(network[3])}, {len(network[7])}> {name}Network = {{\n"
            f"\t{options['speed_scale']},\n\t{options['correction_scale']},\n" + "".join("\t" + block(v) + ",\n" for v in network) + "};\n")


def make_up(path):
    """Writes 20 minutes of movement that repeats evenly for 8 seconds at a time, as Pimax would report it."""
    random = np.random.default_rng(5)
    count, length = round(1200 / STEP), round(8 / STEP)
    result = np.zeros(count, POSE_ROW)
    result["time"] = 100 + np.arange(count) * STEP

    def wander(slowest, fastest, lowest, highest):
        velocity = np.zeros((count, 3))
        t = np.arange(length) * STEP
        ease = np.clip(np.minimum(t, 8 - t), 0, 1)
        ease = ease * ease * (3 - 2 * ease)
        for start in range(0, count - length + 1, length):
            hz = np.exp(random.uniform(np.log(lowest), np.log(highest)))
            speed = np.exp(random.uniform(np.log(slowest), np.log(fastest)))
            axis = random.normal(size=3)
            phase = random.uniform(0, 2 * np.pi, 3)
            waves = np.sin(2 * np.pi * hz * np.exp(random.normal(size=3) * 0.15) * t[:, None] + phase)
            velocity[start:start + length] = ease[:, None] * speed * axis / np.linalg.norm(axis) * waves
        return velocity

    for device, name in enumerate(["head", "hand", "hand"]):
        is_head = device == 0
        velocity = wander(*((0.02, 0.6, 0.3, 1.5) if is_head else (0.05, 2.5, 0.4, 2.5)))
        turn = wander(*((0.1, 4, 0.3, 1.5) if is_head else (0.2, 8, 0.4, 2.5)))
        middle = lambda v: np.concatenate([np.zeros((1, 3)), (v[1:] + v[:-1]) / 2 * STEP])
        orientation = np.zeros((count, 4))
        now = np.array([[0, 0, 0, 1.0]])
        for i, step in enumerate(from_vector(middle(turn))):
            now = multiply(now, step[None])
            now /= np.linalg.norm(now)
            orientation[i] = now[0]
        out = result["devices"][:, device]
        out[:, 0] = 3
        out[:, 1:5] = multiply(orientation, from_vector(turn * PARTS[name + "Rotation"]["delay"]))
        out[:, 5:8] = [1, 1.2, 0] + np.cumsum(middle(velocity), 0) + velocity * PARTS[name + "Position"]["delay"]
        out[:, 8:11] = turn
        out[:, 11:14] = velocity
        result["devices"][:, device] = out
    result.tofile(path)


def fit(parts, even_parts, even):
    count = len(parts[0].knots) * (len(parts[0].lags[0]) + len(parts[0].lags[1]) + 1)
    ahead = np.stack([np.ones(len(AHEAD)), AHEAD / AHEAD_UNIT], 1)
    weights = None
    for _ in range(3):  # what is large depends on the weights
        sums = [np.zeros((count, count)), np.zeros((count, len(AHEAD)))]
        for part in parts:
            part.add_to(sums, weights)
        if even > 0:
            extra = [np.zeros_like(s) for s in sums]
            for part in even_parts:
                part.add_to(extra, None)
            share = even * sum(len(p.rows) for p in parts) / sum(len(p.rows) for p in even_parts)
            sums = [s + e * share for s, e in zip(sums, extra)]
        matrix = np.kron(ahead.T @ ahead, sums[0])
        matrix += np.eye(len(matrix)) * 1e-5 * np.trace(matrix) / len(matrix)
        weights = np.linalg.solve(matrix, (sums[1] @ ahead).T.reshape(-1)).reshape(2, -1) / parts[0].scale
    return weights


def write(name, part, weights, settings):
    lags = settings["lags"]
    table = weights.reshape(2, len(part.knots), -1).copy()
    table[:, :, len(lags[0]):] *= 0.01
    table[1] /= AHEAD_UNIT
    line = lambda values: "{ " + ", ".join("%.4g" % v for v in values) + " }"
    sets = lambda values: "\t{\n" + "".join("\t\t" + line(v) + ",\n" for v in values) + "\t},\n"
    return (f"// {settings['comment']}\n"
            f"inline constexpr PoseFilterWeights<{len(part.knots)}, {len(lags[0])}, {len(lags[1])}> {name} = {{\n"
            f"\t{settings['delay']},\n\t{line(settings['speeds'])},\n\t{line(np.array(lags[0]) / 1000)},\n"
            f"\t{line(np.array(lags[1]) / 1000)},\n{sets(table[0])}{sets(table[1])}}};\n")


def main():
    session = Path(sys.argv[1]) / "poses.bin"
    header = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / "../CustomHeadsetOpenVR/src/Helpers/PoseFilterWeights.h"
    time = np.array(np.memmap(session, POSE_ROW, "r")["time"])
    text = header.read_text()
    text = text[:text.index("// " + PARTS["headPosition"]["comment"])]
    with tempfile.TemporaryDirectory() as folder:
        real, even = Path(folder) / "real", Path(folder) / "even"
        real.mkdir()
        even.mkdir()
        make_up(even / "poses.bin")
        even_time = np.fromfile(even / "poses.bin", POSE_ROW)["time"]
        for source, target in ((session.resolve(), real), (even / "poses.bin", even)):
            subprocess.run([str(HERE / "filter_input.cmd"), str(source), str(target)], check=True, shell=True)
        blocks, networks = [], []
        for name, settings in PARTS.items():
            read = lambda where, device: np.fromfile(where / (device + ".bin"), INPUT_ROW)
            parts = [Part(time, read(real, device), **settings) for device in settings["devices"]]
            even_parts = [Part(even_time, read(even, device), made_up=True, **settings) for device in settings["devices"]]
            print(name, "from", sum(len(p.rows) for p in parts), "samples", flush=True)
            weights = fit(parts, even_parts, settings["even"])
            blocks.append(write(name, parts[0], weights, settings))
            if "network" in settings:
                networks.append(write_network(name, train(parts, even_parts, weights, settings), settings))
    header.write_text(text + "\n".join(blocks + networks))


if __name__ == "__main__":
    main()
