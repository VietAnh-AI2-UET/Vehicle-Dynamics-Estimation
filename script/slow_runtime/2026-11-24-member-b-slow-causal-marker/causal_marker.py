"""Derive a source fence from observations available before the first RLS publication."""

from types import SimpleNamespace

from capture_marker_study import prior
from force_learner import ForceLearner
from paired_witness import replay
from run_transition_rls import make_witness
from transition_learner import directed_shift


def raw_evidence(rows,nominal,options,rules,plan,scales):
    """Forecast with frozen nominal ratios on a fixed older segment and a later one."""
    interval=replay.tick(plan['check_s'])
    duration=replay.tick(plan['witness_s'])
    gap=replay.tick(plan['source_gap_s'])
    past=replay.tick(plan['support_s'])
    check=make_witness(rows,nominal,options.experiment['fit'],plan['witness_s'],rules['minimum_speed_mps'])
    theta=[nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg,
           nominal.inertia_kgm2/nominal.mass_kg]
    evidence={}
    for now in range(0,len(rows),interval):
        stamp=now-duration-gap
        first=stamp-past
        if first<0 or rows[now]['sample'] is None:
            evidence[now]=None
            continue
        reference=SimpleNamespace(stamp=stamp,second=SimpleNamespace(first=first),theta=theta)
        proof=check(reference,now,rows[now]['identity'])
        if proof is None:
            evidence[now]=None
            continue
        assert stamp<proof['oldest_tick']<=proof['start_tick']<=proof['stop_tick']==now
        values=proof['metrics']
        score=min(values[k]/scales[k] for k in ('yaw_drift','force_drift'))
        evidence[now]=dict(score=score,metrics=values,reference_end=stamp,
                           oldest_tick=proof['oldest_tick'],stop_tick=now)
    return evidence


class RiseWatch:
    def __init__(self,plan,threshold):
        self.threshold=threshold
        self.high_needed,self.low_needed=(plan[k] for k in ('consecutive_high','consecutive_low'))
        self.spacing=replay.tick(plan['minimum_spacing_s'])
        self.reset()

    def reset(self):
        self.above=self.below=0
        self.last=-self.spacing
        self.armed=True

    def step(self,tick,score):
        if score is None:
            self.above=self.below=0
            return False
        if score>=self.threshold:
            self.above += 1
            self.below=0
        else:
            self.below += 1
            self.above=0
            if self.below>=self.low_needed and tick-self.last>=self.spacing:
                self.armed=True
        if self.armed and self.above>=self.high_needed:
            self.armed=False
            self.last=tick
            return True
        return False


class MarkedForceLearner(ForceLearner):
    def __init__(self,*args,policy,evidence,raw_plan,marker_log,**kwargs):
        super().__init__(*args,**kwargs)
        self.mode=policy
        self.evidence=evidence
        self.marker_log=marker_log
        self.renewed=False
        self.watch=RiseWatch(raw_plan,int(policy.split('-')[1])/100.) if policy.startswith('raw-') else None

    def cut(self,now,fence,proof):
        pending=self.pending
        assert self.version==0 and fence<=now
        if pending is not None:
            self.note_event(dict(tick=now,reason='marker_cancelled',stage_tick=pending.stamp))
        self.pending=None
        self.candidates.clear()
        self.fence=max(self.fence,fence)
        self.marker_log(dict(notice_tick=now,fence_tick=self.fence,mode=self.mode,proof=proof,
            held_version=self.version,identity=self.identity,packet_sha256=self.rows[now]['sha'],
            cancelled_stage=pending.stamp if pending else None))

    def step(self,stamp,identity,gate,window,scheduled,source_valid):
        if identity!=self.identity:
            self.renewed=False
            if self.watch:
                self.watch.reset()
        elif self.version==0 and self.watch is not None and stamp in self.evidence:
            proof=self.evidence[stamp] if source_valid else None
            if self.watch.step(stamp,proof['score'] if proof else None):
                self.cut(stamp,stamp,proof)
        return super().step(stamp,identity,gate,window,scheduled,source_valid)

    def commit(self,stamp,candidate,probe):
        if (self.mode=='renew' and self.version==0 and not self.renewed
                and directed_shift(candidate.first.independent,candidate.second.independent,self.theta,self.shift)):
            assert probe is not None and probe['gate'] and candidate.stamp<probe['oldest_tick']
            self.renewed=True
            self.cut(stamp,probe['oldest_tick'],probe)
            return self.record('marker_cancelled')
        return super().commit(stamp,candidate,probe)
