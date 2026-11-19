"""Scorer-only raw references, exact target timestamps; no interpolation."""
import csv
from math import isfinite,pi

import numpy as np

from script.log_loader.signals import SIGNALS
from script.log_loader.refs import REF_TIERS,TRUTH_ONLY


def _read(path,allowed):
    if path is None:return None
    with path.open(newline='',encoding='utf-8-sig') as f:
        reader=csv.DictReader(f);names=reader.fieldnames
        if not names or len(names)!=len(set(names)) or 't' not in names or set(names)-allowed:
            raise ValueError('reference CSV schema is incompatible')
        result={};last=None
        for row in reader:
            try:t=float(row['t'])
            except (ValueError,TypeError):raise ValueError('invalid reference time') from None
            if not isfinite(t) or last is not None and t<=last:raise ValueError('reference times must strictly increase')
            key=round(t,9)
            if key in result:raise ValueError('duplicate reference target time')
            try:result[key]={k:float(row[k]) if row[k] else np.nan for k in names if k!='t'}
            except (ValueError,TypeError):raise ValueError('reference value must be numeric or empty') from None
            last=t
        if not result:raise ValueError('empty reference CSV')
        return result


def exact_references(gt_path,truth_path,target_t):
    gt=_read(gt_path,{'t'}|{s.csv_name for s in SIGNALS if s.source=='gt'})
    truth=_read(truth_path,{'t'}|set(REF_TIERS)|TRUTH_ONLY)
    refs={};tiers={};notes=[]
    keys=[round(float(t),9) for t in target_t]
    def aligned(table,column,scale=1.):
        return np.array([table.get(t,{}).get(column,np.nan)*scale for t in keys])
    if gt:
        present=set(next(iter(gt.values())))
        for name,column,scale,tier in (
            ('vy_ref','Ego lateral velocity',1.,'Reference'),('r_ref','Ego yaw rate',pi/180,'Reference'),
            ('ay_ref','Ego lateral acceleration',1.,'Reference'),('ax_ref','Ego forward acceleration',1.,'Reference'),
            ('grade_ref','Ego pitch',pi/180,'Approximate reference')):
            if column in present:refs[name]=aligned(gt,column,scale);tiers[name]=tier
        if {'Ego forward velocity','Ego lateral velocity'}<=present:
            vx=aligned(gt,'Ego forward velocity');vy=aligned(gt,'Ego lateral velocity')
            refs['beta_ref']=np.where(vx>=1.,np.arctan2(vy,np.maximum(vx,1e-6)),np.nan);tiers['beta_ref']='Reference'
        if 'Ego roll' in present and (not truth or 'bank_ref' not in next(iter(truth.values()))):
            notes.append('Bank GT needs bank_ref in simulator truth; Ego roll includes body roll.')
    if truth:
        for name in next(iter(truth.values())):
            refs[name]=aligned(truth,name);tiers[name]='Reference'
    if (gt or truth) and not any(np.isfinite(a).any() for a in refs.values()):
        notes.append('No reference samples match the target clock; references are not interpolated.')
    return refs,tiers,notes
