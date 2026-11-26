"""Keep the first causal source fence for a single transition before publication."""

from causal_marker import MarkedForceLearner


class HoldFirst(MarkedForceLearner):
    def __init__(self, *args, repeat_log, **kwargs):
        super().__init__(*args, **kwargs)
        self.repeat_log = repeat_log
        self.anchor = None

    def step(self, stamp, identity, gate, window, scheduled, source_valid):
        if identity != self.identity:
            self.anchor = None
        return super().step(stamp, identity, gate, window, scheduled, source_valid)

    def cut(self, now, fence, proof):
        if self.anchor is None:
            super().cut(now, fence, proof)
            self.anchor = self.fence
            return
        self.repeat_log(dict(
            notice_tick=now, first_marker_tick=self.anchor, current_fence_tick=self.fence,
            held_version=self.version, identity=self.identity, packet_sha256=self.rows[now]['sha'],
            pending_stage=self.pending.stamp if self.pending else None, proof=proof))
