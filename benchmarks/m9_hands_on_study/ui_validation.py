"""Score the application classifier against the previous frozen M9 simulation trial."""
import argparse
from itertools import product

from stability_study import FROZEN, HERE, SETS, decide, load_case, metrics, np, save, summary
from vde.hands_on_m10 import decisions, evidence


def run(group, tune):
    rows = []
    for i in range(SETS[group]):
        t,w,b,y = load_case(group,i)
        prev = decide(b,evidence(np.nan_to_num(t),w),FROZEN)
        outputs = {"previous":prev,"torque_dwell":b}
        valid = np.isfinite(t) & (b>=0)
        segments = np.flatnonzero(np.diff(np.r_[False,valid,False])).reshape(-1,2)
        features = [(a,z,evidence(t[a:z],w[a:z])) for a,z in segments]
        for config in (list(product([.10,.16], [3,5], [2,4])) if tune else [None]):
            options = {} if config is None else dict(zip(("effort_min","entry_frames","release_frames"),config))
            flags = np.full(len(t),-1)
            for a,z,ev in features:
                flags[a:z] = decisions(*ev,**options)
            outputs[str(config) if tune else "ui_m10"] = flags
        rows.extend(dict(case=i,method=k,**metrics(p,y)) for k,p in outputs.items())
    save(HERE/f"ui_{group}_cases.csv",rows)
    pooled = [dict(method=k,**summary([r for r in rows if r["method"]==k])) for k in outputs]
    save(HERE/f"ui_{group}_summary.csv",pooled)
    for r in pooled:
        print(group,r['method'],*(round(r[k],3) for k in
              ('fp_pct','mixed_fp_pct','fn_pct','short_runs','on_within200','on_events','on_p95','off_p50')))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("phase",choices=("tune","validate"))
    phase = parser.parse_args().phase
    for group in (("confirmation","confirmation_noise") if phase=="tune" else ("standard","ui_validation","ui_validation_noise")):
        run(group,phase=="tune")
