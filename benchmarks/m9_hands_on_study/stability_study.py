"""Paired M9 validation at 100 Hz. Run from the local research directory or the repo root."""
import argparse
import csv
from dataclasses import dataclass
from itertools import product

from learn_release import HERE, SETS, SELECTED, classify, delayed, fit_model, load_case, mean, np, probability, signals
from research_release import score


@dataclass(frozen=True)
class Settings:
    entry_frames: int
    slow_exit_frames: int
    release_level: float


FROZEN = Settings(entry_frames=5, slow_exit_frames=12, release_level=.30)


def change_inputs(t, w):
    torque = np.nan_to_num(t)
    angle = .01*np.cumsum(w)
    target = torque + 30*angle + w
    extra = []
    for n in (2,4,8,14):
        anchor = delayed(mean(torque, 4),n)
        direction = np.sign(anchor)
        for x in (torque, w, target):
            avg = mean(x,3)
            delta = avg-delayed(avg,n)
            residual = delta-delayed(delta,n)
            noise = delayed(mean(abs(residual),15),n)+.02
            extra.extend((direction*delta*6,direction*residual*8,direction*residual/noise))
    return np.column_stack((signals(t,w),np.arcsinh(np.column_stack(extra)))).astype(np.float32)


def train_change():
    rng = np.random.default_rng(921)
    xs, ys = [], []
    for i in range(SETS["train"]):
        t,w,b,y = load_case("train",i)
        start = np.r_[False,np.diff(y)==-1]
        age = np.arange(len(y)) - np.maximum.accumulate(np.where(start,np.arange(len(y)),-1000))
        recent = (age >= 2) & (age <= 34) & (y==0)
        keep = (b>=0) & (recent | (rng.random(len(y)) < .12) | ((y==0) & (b==1)))
        xs.append(change_inputs(t,w)[keep])
        ys.append(recent[keep])
    fit_model(xs,ys,rng,HERE/"change_weights.npz")


def evidence(t, w, prob, change):
    torque = np.nan_to_num(t)
    avg = mean(torque, 3)
    prior = delayed(mean(torque, 8), 5)
    direction = np.sign(prior)
    level = abs(prior)
    # Compare the current speed and torque with the previous held effort.
    unload = ((level > .35) & (direction * (prior - avg) > np.maximum(.045, .08*level))
              & (direction * (mean(w, 2) - delayed(mean(w, 3), 5)) < -.022))
    contact = mean(prob, 3)
    # Require stronger change evidence when continued contact still scores highly.
    release = mean(change,2) * (1.35 - .8*contact)
    return contact, abs(mean(torque, 5)), unload, release


def decide(base, evidence_arrays, settings):
    p, signed_effort, unload, change = evidence_arrays
    pred = np.full(len(base), -1, dtype=int)
    active = False
    rise = fall = 0
    for i, valid in enumerate(base >= 0):
        if not valid:
            active, rise, fall = False, 0, 0
            continue
        if active:
            fall = fall+1 if p[i] < .65 else 0
            if ((change[i] >= settings.release_level) or (unload[i] and p[i] < .6) or p[i] < .12
                    or fall >= settings.slow_exit_frames):
                active, rise, fall = False, 0, 0
        else:
            positive = p[i] >= .92 and signed_effort[i] >= .24 and change[i] < .10
            rise = rise+1 if positive else 0
            if rise >= settings.entry_frames:
                active, rise, fall = True, 0, 0
        pred[i] = int(active)
    return pred


def metrics(pred, y):
    result = score(pred,y)
    result["onset_ms"] = score(np.where(pred < 0, -1, 1-pred), 1-y)["delays_ms"]
    switches = (pred[1:] != pred[:-1]) & (pred[1:] >= 0) & (pred[:-1] >= 0)
    result["switches"] = int(switches.sum())
    short = 0
    boundaries = np.r_[0, np.flatnonzero(pred[1:] != pred[:-1])+1, len(pred)]
    for a,b in zip(boundaries[1:-2], boundaries[2:-1]):
        if b-a <= 10 and pred[a-1] == pred[b] and pred[b] >= 0 and pred[a] >= 0 and np.all(y[a-1:b+1] == y[a]):
            short += 1
    result["short_runs"] = short
    return result


def save(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def summary(rows):
    def sum_field(group, key):
        return sum(int(r[key]) for r in group)
    def rates(group, a, b):
        return 100*sum_field(group,a)/sum_field(group,b)
    mixed = [r for r in rows if r["delays_ms"]]
    values = dict(fp_pct=rates(rows,"fp","off"), mixed_fp_pct=rates(mixed,"fp","off"),
                  fn_pct=rates(rows,"fn","on"), coverage=rates(rows,"valid","frames"),
                  mixed_pass=sum(100*int(r["fp"])<int(r["off"]) for r in mixed), mixed=len(mixed),
                  worst_fp_pct=max(100*int(r["fp"])/int(r["off"]) for r in rows),
                  switches=sum_field(rows,"switches"), short_runs=sum_field(rows,"short_runs"))
    for key,prefix in [("onset_ms","on"),("delays_ms","off")]:
        delays = [int(x) for r in rows for x in r[key].split()]
        detected = [v for v in delays if v>=0]
        values.update({prefix+"_events":len(delays),prefix+"_miss":len(delays)-len(detected),
                       prefix+"_within200":sum(v<=200 for v in detected),
                       prefix+"_p50":np.percentile(detected,50),prefix+"_p95":np.percentile(detected,95),
                       prefix+"_max":max(detected)})
    return values


def evaluate(group, configs, model, change_model):
    rows = []
    for i in range(SETS[group]):
        t,w,b,y = load_case(group,i)
        prob = probability(signals(t,w),model)
        change = probability(change_inputs(t,w),change_model)
        ev = evidence(t,w,prob,change)
        outputs = {"UI":b,"v1":classify(b,t,prob,*SELECTED)}
        for setting in configs:
            name = f"e{setting.entry_frames}-d{setting.slow_exit_frames}-r{setting.release_level}"
            outputs[name] = decide(b,ev,setting)
        rows.extend(dict(case=i,method=k,**metrics(v,y)) for k,v in outputs.items())
    save(HERE/f"stability_{group}.csv",rows)
    pooled = [dict(group=group,method=name,**summary([r for r in rows if r["method"]==name])) for name in outputs]
    save(HERE/f"stability_{group}_summary.csv",pooled)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=("train","tune","confirm"))
    args = parser.parse_args()
    if args.phase == "train":
        train_change()
        raise SystemExit(0)
    configs = [Settings(*v) for v in product([5,7], [5,12], [.20,.30,.40])] if args.phase=="tune" else [FROZEN]
    groups = ("standard","test","noisy") if args.phase=="tune" else ("confirmation","confirmation_noise")
    with np.load(HERE/"release_weights.npz") as archive:
        model = dict(archive)
    with np.load(HERE/"change_weights.npz") as archive:
        change_model = dict(archive)
    for group in groups:
        evaluate(group, configs, model, change_model)
