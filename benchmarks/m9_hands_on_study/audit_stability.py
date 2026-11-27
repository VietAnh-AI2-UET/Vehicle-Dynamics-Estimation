"""Reconcile the selected run with the exported M10 log and the paired-case score tables."""
import csv
import hashlib
import platform
from pathlib import Path

import scipy
from stability_study import (FROZEN, HERE, SELECTED, change_inputs, classify, decide, evidence, load_case,
                             metrics, np, probability, save, signals)
from benchmarks.member_a_adapter import handwheel_frame
from vde.driver_torque import HandwheelCalibration, HandwheelTorqueEstimator


def predict(t,w,b):
    contact = probability(signals(t,w), contact_model)
    change = probability(change_inputs(t,w), change_model)
    return decide(b,evidence(t,w,contact,change),FROZEN)


def read(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def failure_audit():
    results = []
    for i in range(64):
        t,w,b,y = load_case("test",i)
        old = classify(b,t,probability(signals(t,w),contact_model),*SELECTED)
        fp = (old==1) & (y==0)
        off = int((y==0).sum())
        if fp.sum()*100 < off:
            continue
        pos = np.arange(len(y))
        age = pos - np.maximum.accumulate(np.where(np.r_[True,y[1:]!=y[:-1]],pos,0))
        new = metrics(predict(t,w,b),y)
        results.append(dict(case=i,off=off,previous_fp=int(fp.sum()),fp_0_90ms=int((fp & (age<10)).sum()),
                            fp_100_240ms=int((fp & (age>=10) & (age<25)).sum()),
                            fp_250ms_up=int((fp & (age>=25)).sum()),selected_fp=new["fp"],
                            selected_delays_ms=new["delays_ms"]))
    save(HERE/"seven_cases.csv",results)


def exported_demo():
    root = HERE.parents[1]
    folder = root/"data/m9-hands-on-local/lane_keep"
    if not (folder/"lane_keep-ego.csv").exists():
        from script.sim.run import run
        run(root/"script/sim/configs/lane_keep.yaml",folder.parent)
    cal = {r["parameter"]:float(r["value"]) for r in read(folder/"vehicle-handwheel.csv")}
    est = HandwheelTorqueEstimator(HandwheelCalibration(cal["J_sw"],cal["B_sw"],cal["T_fric_sw"],"M10"),
                                   driver_actor="simulated_driver")
    values = []
    for row in read(folder/"lane_keep-ego.csv"):
        f = handwheel_frame(row,float(row["t"]),"csv")
        out = est.step(f)
        values.append((np.nan if out.driver_torque_nm is None else out.driver_torque_nm,
                       f.omega_sw.signal.value,-1 if out.hands_on is None else int(out.hands_on)))
    t,w,b = np.array(values).T
    pred = predict(t,w,b.astype(int))
    ref = read(folder/"lane_keep-sim-truth.csv")
    y = np.array([int(r["hands_on_ref"]) for r in ref])
    sim_t,sim_w,sim_b,sim_y = load_case("standard",0)
    assert np.array_equal(pred,predict(sim_t,sim_w,sim_b)) and np.array_equal(y,sim_y)
    for n in (1,5,40,290,309,2499,2504,2511,3104,3388):
        assert np.array_equal(pred[:n],predict(t[:n],w[:n],b[:n]))
    np.savetxt(HERE/"demo_flags.csv",np.column_stack(([float(r["t"]) for r in ref],t,b,pred,y)),
               delimiter=",",fmt=("%.2f","%.6f","%d","%d","%d"),
               header="t,driver_torque_nm,ui_hands_on,selected_hands_on,scheduled_hands_on",comments="")


def confidence():
    rows = []
    for group in ("confirmation","confirmation_noise"):
        records = read(HERE/f"stability_{group}.csv")
        for method in dict.fromkeys(r["method"] for r in records):
            mixed = [r for r in records if r["method"]==method and r["delays_ms"]]
            counts = np.array([[int(r["fp"]),int(r["off"])] for r in mixed])
            sample = np.random.default_rng(737).integers(len(mixed),size=(10000,len(mixed)))
            totals = counts[sample].sum(axis=1)
            low,high = np.percentile(100*totals[:,0]/totals[:,1],(2.5,97.5))
            rows.append(dict(group=group,method=method,cases=len(mixed),fp=sum(counts[:,0]),off=sum(counts[:,1]),
                             cluster_bootstrap_low_pct=low,cluster_bootstrap_high_pct=high))
    save(HERE/"mixed_uncertainty.csv",rows)


if __name__ == "__main__":
    with np.load(HERE/"release_weights.npz") as a, np.load(HERE/"change_weights.npz") as b:
        contact_model, change_model = dict(a), dict(b)
    failure_audit()
    exported_demo()
    confidence()
    root = HERE.parents[1]
    files = [*HERE.glob("*.py"),*HERE.glob("*weights.npz"),root/"benchmarks/member_a_adapter.py",
             root/"vde/driver_torque.py",*(root/"script/sim").glob("*.py"),
             *(root/"script/sim/configs").glob("lane_keep*"),root/"script/sim/configs/vehicle-true.csv"]
    save(HERE/"source_hashes.csv",[dict(path=p.relative_to(root).as_posix(),
         sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(files)])
    print("Verified exported flags and 10 causal prefixes.",platform.python_version(),np.__version__,scipy.__version__)
