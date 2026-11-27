"""Causal hands-on classification of calibrated 100 Hz M10 exports."""
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.special import expit


def delayed(x, frames):
    return np.r_[np.repeat(x[0], min(frames, len(x))), x[:-frames]]


def mean(x, frames):
    padded = np.r_[0., np.cumsum(np.r_[np.repeat(x[0], frames-1), x])]
    return (padded[frames:] - padded[:-frames]) / frames


def evidence(torque, speed):
    angle = np.cumsum(speed) * .01
    target = torque + 30 * angle + speed
    t, w, q = [mean(x, 3) for x in (torque, speed, target)]
    contact_features = []
    for n in (3, 7, 15, 32):
        direction = np.sign(delayed(t, n))
        contact_features.extend((abs(mean(torque, n)), mean(abs(torque), n), mean(abs(speed), n),
            direction * mean(speed, n), direction*(t-delayed(t,n)), direction*(q-delayed(q,n)),
            direction*(w-delayed(w,n)), direction*(q-2*delayed(q,n)+delayed(q,2*n)),
            direction*(t-2*delayed(t,n)+delayed(t,2*n))))
    contact_x = np.arcsinh(np.column_stack(contact_features)*4).astype(np.float32)
    change_features = []
    for n in (2, 4, 8, 14):
        direction = np.sign(delayed(mean(torque,4),n))
        for avg in (t,w,q):
            delta = avg-delayed(avg,n)
            residual = delta-delayed(delta,n)
            noise = delayed(mean(abs(residual),15),n)+.02
            change_features.extend((direction*delta*6,direction*residual*8,direction*residual/noise))
    change_x = np.column_stack((contact_x,np.arcsinh(np.column_stack(change_features)))).astype(np.float32)
    models = _models()
    contact = mean(_predict(contact_x, models["contact"]),3)
    change = mean(_predict(change_x, models["change"]),2) * (1.35-.8*contact)
    prior = delayed(mean(torque,8),5)
    direction = np.sign(prior)
    unload = ((abs(prior)>.35) & (direction*(prior-t)>np.maximum(.045,.08*abs(prior)))
              & (direction*(mean(speed,2)-delayed(w,5))<-.022))
    return contact, abs(mean(torque,5)), unload, change


@lru_cache(maxsize=1)
def _models():
    with np.load(Path(__file__).with_name("m10_hands_on_weights.npz"), allow_pickle=False) as f:
        return {name:{k:f[f"{name}_{k}"] for k in ("center","scale","p0","p1","p2","p3","p4","p5")}
                for name in ("contact","change")}


def _predict(x, model):
    x = (x-model["center"])/model["scale"]
    for j in (0,2):
        x = np.tanh(x@model[f"p{j}"]+model[f"p{j+1}"])
    return expit(x@model["p4"]+model["p5"]).ravel()


def decisions(contact, effort, unload, release, *, effort_min=.16, entry_frames=3, release_frames=2):
    active = False
    rise = fall = release_run = 0
    last_exit = -100
    flags = np.empty(len(contact), dtype=bool)
    for i, p in enumerate(contact):
        if active:
            fall = fall+1 if p<.65 else 0
            release_run = release_run+1 if release[i]>=.30 else 0
            if (release_run>=release_frames or release[i]>=.72 or (unload[i] and (p<.60 or release[i]>=.30))
                    or p<.12 or fall>=12):
                active = False
                last_exit = i
                rise = fall = release_run = 0
        else:
            positive = p>=.90 and effort[i]>=effort_min and release[i]<.10
            rise = rise+1 if positive else 0
            if rise>=entry_frames and i-last_exit>10:
                active = True
                rise = fall = release_run = 0
        flags[i] = active
    return flags


def classify_replay(torque, speed, qualified, **settings):
    """Split on every unavailable frame. A new segment has no pre-gap evidence."""
    valid = np.asarray(qualified, dtype=bool) & np.isfinite(torque) & np.isfinite(speed)
    edges = np.flatnonzero(np.diff(np.r_[False, valid, False]))
    flags = np.full(len(valid), -1, dtype=np.int8)
    for start, end in edges.reshape(-1, 2):
        flags[start:end] = decisions(*evidence(torque[start:end], speed[start:end]), **settings)
    return flags
