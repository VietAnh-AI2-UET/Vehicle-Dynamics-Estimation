"""Local reviewed be6fb93 reader, isolated from runtime and package selection.

Same source/units/holds contract as the frozen develop evaluation reader.
Importing this module never changes sys.path or another package namespace.
"""
import csv
from math import isfinite, radians
from pathlib import Path

from script.log_loader.signals import SIGNALS
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.state_estimator import NominalVehicleParameters
from vde.state_pipeline import EgoSample

ROOT = Path(__file__).resolve().parents[3]


def table(path):
    with Path(path).open(newline='',encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


# Optional ego column from LKA scenarios (driver_override). It is the LKA command, not a reference,
# and this reader never reads it; tab (e) needs it for override detection (M9).
LKA_OVERLAY = 'Applied LKA overlay torque (Nm)'


def samples(path,identity,coordinate):
    expected = ['t']+[s.csv_name for s in SIGNALS if s.source == 'ego']
    with Path(path).open(newline='',encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames not in (expected, expected+[LKA_OVERLAY]):
            raise ValueError('unexpected ego schema; no reference inputs accepted')
        channels = [('Vehicle speed','v',1/3.6,2),('Standstill','standstill',1.,2),
            ('Yaw rate, raw','r',radians(1),1),('Lateral acceleration, raw','ay',1.,1),
            ('Longitudinal acceleration, raw','ax',1.,1),('Steering wheel angle','steer',radians(1),1)]
        channels += [(name+' wheel speed','v_'+w,1/3.6,2) for name,w in
                     [('Front left','fl'),('Front right','fr'),('Rear left','rl'),('Rear right','rr')]]
        held = {}
        for k,row in enumerate(reader):
            t = float(row['t'])
            if not isfinite(t) or abs(t-k*.01) > 1e-9:
                raise ValueError('time grid; no interpolation performed')
            sig = {}
            for raw,key,scale,every in channels:
                value = float(row[raw]) if row[raw] else None
                if value is not None and not isfinite(value): value = None
                if key == 'standstill' and value not in (None,0.,1.):
                    raise ValueError('standstill must be 0/1')
                if k % every == 0: held[key] = (value,t)
                elif value != held[key][0]:
                    raise ValueError('held raw value changed outside declared source update')
                val,source = held[key]
                normalized = bool(val) if key == 'standstill' and val is not None else val*scale if val is not None else None
                sig[key] = Signal(normalized,val is not None,source)
            frame = M2InputFrame(FrameId(identity,0,k),t,coordinate,
                GateSample(t,sig['standstill'],sig['v'],sig['r'],tuple(sig['v_'+w] for w in ('fl','fr','rl','rr'))),
                sig['ax'],sig['ay'])
            yield EgoSample(frame,sig['steer'],0)


def nominal(measured):
    m = {r['parameter']:float(r['value']) for r in table(measured)}
    n = {r['parameter']:float(r['value']) for r in table(ROOT/'data/ui-online-local/nominal-override.csv')}
    return NominalVehicleParameters(m['m'],n['Iz'],m['lf'],m['lr'],n['Cf0'],n['Cr0'],m['steering_ratio'])


def scoring_references(directory,name):
    refs = table(directory/(name+'-sim-truth.csv'))
    gt = table(directory/(name+'-gt.csv'))
    if len(refs) != len(gt) or any(float(r['t']) != float(g['t']) for r,g in zip(refs,gt)):
        raise ValueError('scoring gt/truth time mismatch; no interpolation')
    return [dict(r,ay_ref=float(g['Ego lateral acceleration'])) for r,g in zip(refs,gt)]
