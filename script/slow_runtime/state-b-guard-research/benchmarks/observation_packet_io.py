"""Lossless original observation DTO decoder; reads captured ego/evidence only."""
from dataclasses import asdict
import gzip
import json

from vde.ay_bias_pilot import AyBiasResult, AyModelEvidence
from vde.backend_contract import ParameterSnapshot
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.integrated_state_b import IntegratedResult, JointNative
from vde.lateral_calibration import SensorBinding
from vde.m3_m5_observation import ObservationPacket
from vde.online_bias_pilot import BiasPilotEvidence, BiasPoint, OnlineBiasResult
from vde.simulation_estimates import SimulationChannel
from vde.state_continuity import ContinuityResult
from vde.state_pipeline import EgoSample


def tuples(v):
    return tuple(tuples(x) for x in v) if isinstance(v, list) else v


def fid(v): return FrameId(**v)
def signal(v): return Signal(**v) if v is not None else None
def channel(v): return SimulationChannel(**{k: tuples(x) for k, x in v.items()}) if v is not None else None


def decode(payload):
    data = payload['packet']
    s, out = dict(data['sample']), dict(data['estimate'])
    raw, ego = dict(s['raw']), dict(s['raw']['ego'])
    for key in ('standstill', 'v', 'r'): ego[key] = signal(ego[key])
    ego['wheels'] = tuple(signal(x) for x in ego['wheels']) if ego['wheels'] is not None else None
    raw.update(frame_id=fid(raw['frame_id']), ego=GateSample(**ego), ax=signal(raw['ax']), ay=signal(raw['ay']))
    s.update(raw=M2InputFrame(**raw), steering_wheel_angle=signal(s['steering_wheel_angle']))
    e = dict(data['model_evidence'])
    sensors = dict(e['sensors']); sensors['binding'] = SensorBinding(**sensors['binding'])
    e.update(sensors=BiasPilotEvidence(**sensors), nominal_signature=tuples(e['nominal_signature']))
    params = {k: tuples(v) for k, v in data['parameters'].items()}
    params['frame_id'] = fid(params['frame_id'])
    producer = dict(out['bias_producer'])
    accepted = {k: tuples(v) for k, v in producer['accepted_biases'].items()}
    accepted['frame_id'] = fid(accepted['frame_id'])
    for key in ('yaw_bias', 'ax_bias', 'ay_bias'):
        accepted[key] = BiasPoint(**{k: tuples(v) for k, v in accepted[key].items()})
    producer = {k: tuples(v) for k, v in producer.items()}
    producer.update(frame_id=fid(producer['frame_id']), accepted_biases=OnlineBiasResult(**accepted),
        ay_bias=BiasPoint(**{k: tuples(v) for k, v in producer['ay_bias'].items()}))
    cls = ContinuityResult if 'continuity' in producer else AyBiasResult
    producer = cls(**producer)
    for key in ('vy', 'beta', 'yaw', 'bank', 'grade', 'gravity', 'yaw_bias', 'ax_bias', 'ay_bias', 'ay_corr', 'gyro_corr', 'ax_corr'):
        out[key] = channel(out[key])
    assert out['ax_calibration'] is None, 'Integrated/Continuous capture must not silently drop a calibration DTO'
    out['native'] = JointNative(**{k: tuples(v) for k, v in out['native'].items()})
    out.update(frame_id=fid(out['frame_id']), bias_producer=producer,
        correction_covariance=tuples(out['correction_covariance']), assumptions=tuples(out['assumptions']),
        bias_consumption=tuples(out['bias_consumption']))
    packet = ObservationPacket(EgoSample(**s), IntegratedResult(**out), AyModelEvidence(**e),
                                ParameterSnapshot(**params), data['clock_id'])
    assert json.loads(json.dumps(asdict(packet))) == data, 'Capture DTO decode changed original evidence or state'
    return packet


def packets(path):
    with gzip.open(path, 'rt', encoding='utf-8') as f:
        for line in f:
            payload = json.loads(line)
            yield decode(payload), payload['decision']
