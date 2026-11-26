"""Apply the locked force margin to an isolated learner's live pending proposal."""

from dataclasses import replace

from paired_witness import compare_at
from transition_learner import TransitionLearner


class ForceLearner(TransitionLearner):
    def __init__(self,*args,rows,forecast,limits,threshold,**kwargs):
        self.rows,self.forecast,self.limits,self.threshold=rows,forecast,limits,threshold
        super().__init__(*args,witness=self.compare,**kwargs)

    def compare(self,candidate,stamp,identity):
        frame=self.rows[stamp]
        if not frame['gate'] or frame['identity']!=identity:
            return None
        held=replace(candidate,theta=self.theta)
        proof=compare_at(self.forecast,candidate,held,self.rows,stamp,self.limits)
        if proof is None:
            return None
        benefit=proof['held']['force_rmse']-proof['candidate']['force_rmse']
        return dict(proof,failed_metrics=[] if benefit>=self.threshold else ['force_gain'],
                    force_gain_mps2=benefit,threshold_mps2=self.threshold,held_version=self.version,
                    held_theta=self.theta.tolist(),frame_sha256=frame['sha'])
