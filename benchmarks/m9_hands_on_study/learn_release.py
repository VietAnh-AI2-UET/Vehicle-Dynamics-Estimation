"""Research replay of a causal steering-evidence classifier (no time or schedule input)."""
import os
os.environ["OPENBLAS_NUM_THREADS"] = "1"
import argparse
import csv
import numpy as np
from scipy.special import expit
from release_trials import HERE, SETS, load_case
from research_release import score, features as previous_features, prototype


def delayed(x, n):
    return np.r_[np.repeat(x[0], min(n, len(x))), x[:-n]]


def mean(x, n):
    padded = np.r_[np.zeros(1), np.cumsum(np.r_[np.repeat(x[0], n-1), x])]
    return (padded[n:] - padded[:-n]) / n


def signals(torque, speed):
    t = np.nan_to_num(torque)
    w = speed
    angle = np.cumsum(w) * .01
    q = t + 30*angle + w  # effective target of nominal arm, only changes used
    ts, ws, qs = (mean(x, 3) for x in (t, w, q))
    data = []
    for n in (3, 7, 15, 32):
        orientation = np.sign(delayed(ts, n))
        data.extend((abs(mean(t, n)), mean(abs(t), n), mean(abs(w), n),
                     orientation * mean(w, n), orientation*(ts - delayed(ts, n)),
                     orientation*(qs - delayed(qs, n)), orientation*(ws-delayed(ws, n)),
                     orientation*(qs - 2*delayed(qs, n) + delayed(qs, 2*n)),
                     orientation*(ts - 2*delayed(ts, n) + delayed(ts, 2*n))))
    return np.arcsinh(np.stack(data, axis=1) * 4).astype(np.float32)


def train():
    rng = np.random.default_rng(129)
    train_x, train_y = [], []
    for i in range(SETS["train"]):
        t, w, b, y = load_case("train", i)
        transitions = np.r_[False, y[1:] != y[:-1]].astype(float)
        near = mean(transitions, 50) > .005
        # Oversample real transitions and baseline mistakes across both classes.
        keep = (rng.random(len(b)) < .14) | near | ((b != y) & (rng.random(len(b)) < .36))
        keep &= b >= 0
        train_x.append(signals(t, w)[keep])
        train_y.append(y[keep])
    fit_model(train_x, train_y, rng, HERE/"release_weights.npz")


def fit_model(train_x, train_y, rng, destination):
    x = np.concatenate(train_x)
    center = x.mean(0)
    scale = x.std(0).clip(.05)
    x = (x-center)/scale
    y = np.concatenate(train_y)[:,None].astype(np.float32)
    dims = [x.shape[1], 40, 20, 1]
    pars = []
    for a,b in zip(dims, dims[1:]):
        pars.extend([rng.normal(0, 1/np.sqrt(a), (a,b)).astype(np.float32), np.zeros(b,dtype=np.float32)])
    m = [np.zeros_like(p) for p in pars]
    v = [np.zeros_like(p) for p in pars]
    step = 0
    for epoch in range(35):
        order = rng.permutation(len(y))
        for start in range(0,len(order),512):
            ix = order[start:start+512]
            xx = x[ix]
            a = np.tanh(xx@pars[0]+pars[1])
            b = np.tanh(a@pars[2]+pars[3])
            error = (expit(b@pars[4]+pars[5])-y[ix])/len(ix)
            de_b = (error@pars[4].T)*(1-b*b)
            de_a = (de_b@pars[2].T)*(1-a*a)
            grads = [xx.T@de_a, de_a.sum(0), a.T@de_b, de_b.sum(0), b.T@error, error.sum(0)]
            step += 1
            rate = .0015 * (.4 if epoch >= 25 else 1.) * np.sqrt(1-.999**step)/(1-.9**step)
            for j,g in enumerate(grads):
                m[j] *= .9
                m[j] += .1*g
                v[j] *= .999
                v[j] += .001*g*g
                pars[j] -= rate*m[j]/(np.sqrt(v[j])+1e-8)
    np.savez(destination, center=center, scale=scale, **{f"p{i}":p for i,p in enumerate(pars)})


def probability(x, model):
    x = (x-model["center"])/model["scale"]
    for j in (0,2):
        x = np.tanh(x@model[f"p{j}"] + model[f"p{j+1}"])
    return expit(x@model["p4"] + model["p5"]).ravel()


def classify(b, t, prob, cutoff, recover):
    # Recover after a brief loss of torque evidence only within an established hands-on episode.
    pred = b.copy()
    smoothed = mean(prob, 3)
    if recover == "dwell":
        effort = mean(np.abs(np.nan_to_num(t)), 8)
        active, consecutive = False, 0
        last_confirmed = -100
        for i, base in enumerate(b):
            if base < 0:
                active, consecutive, last_confirmed = False, 0, -100
                continue
            newly_confirmed = base and i-last_confirmed >= 50
            if base:
                last_confirmed = i
            eligible = base or (i-last_confirmed < 50 and effort[i] > .15)
            if active:
                active = eligible and smoothed[i] >= cutoff
            else:
                consecutive = consecutive+1 if eligible and smoothed[i] > .86 else 0
                active = consecutive >= 6 or (newly_confirmed and smoothed[i] > .86)
            if active:
                consecutive = 0
            pred[i] = active
        return pred
    pred[(b == 1) & (smoothed < cutoff)] = 0
    if recover:
        recent_on = mean((b == 1).astype(float), 50) > .10
        pred[(b == 0) & recent_on & (smoothed > .90) & (mean(np.abs(np.nan_to_num(t)), 8) > .15)] = 1
    return pred


def evaluate(group, model, configs):
    rows = []
    for i in range(SETS[group]):
        t,w,b,y = load_case(group,i)
        prob = probability(signals(t,w),model)
        options = [("current", b), ("previous", prototype(t,b,previous_features(t,w),.65,True,True))]
        options.extend((f"model-{cutoff}-{recover}", classify(b,t,prob,cutoff,recover)) for cutoff,recover in configs)
        for method, pred in options:
            stable = y[1:] == y[:-1]
            switches = (pred[1:] != pred[:-1]) & (pred[1:] >= 0) & (pred[:-1] >= 0)
            rows.append(dict(case=i,method=method,**score(pred,y),
                             onset_ms=score(np.where(pred<0,-1,1-pred),1-y)["delays_ms"],
                             switches=int(switches.sum()), stable_switches=int((stable & switches).sum())))
    with (HERE/f"release_{group}.csv").open("w",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for name in dict.fromkeys(r["method"] for r in rows):
        part = [r for r in rows if r["method"]==name]
        mixed = [r for r in part if r["delays_ms"]]
        def rate(rs,e,n):
            return 100*sum(r[e] for r in rs)/sum(r[n] for r in rs)
        print(group,name,"FP/FN/mixed FP/valid:", *(round(v,3) for v in (
              rate(part,"fp","off"),rate(part,"fn","on"),rate(mixed,"fp","off"),rate(part,"valid","frames"))))


SELECTED = (.7, "dwell")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action",choices=["train","tune","test"])
    args = parser.parse_args()
    if args.action == "train":
        train()
    else:
        configs = [(s,r) for s in (.4,.6,.7,.8) for r in (False,True,"dwell")] if args.action=="tune" else [SELECTED]
        with np.load(HERE/"release_weights.npz") as archive:
            model = dict(archive)
        for group in (["standard","old"] if args.action=="tune" else ["test","noisy"]):
            evaluate(group,model,configs)
