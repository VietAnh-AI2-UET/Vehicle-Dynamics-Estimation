"""Public composition: legacy equivalence, optional modules and strict binding."""

from dataclasses import replace
import json

import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m5_replay_adapter import M5ReplayRunner
from benchmarks.m6_demo import rls_settings
from benchmarks.m6_integrated_simulation import simulated_stream, calibrated_ay
from vde.bias_feedback import FrameId
from vde.bias_removal import Signal
from vde.driver_torque import (
    BALANCE_EQUATION, POSITIVE_DIRECTION, TORQUE_REFERENCE, DriverTorqueConfig,
    TorqueDeclaration, TorqueFrame, TorqueInput,
)
from vde.lateral_correction import declare_lateral_correction
from vde.online_contract import frame_from_dict, frame_to_dict
from vde.online_pipeline import OnlineConfig, OnlineFrame, OnlinePipeline
from vde.parameter_rls import CorneringRLS
from vde.parameter_selection import select_parameters
from vde.yaw_derivative import CorrectedYawDerivative, aligned_observation


@pytest.fixture
def config():
    return OnlineConfig(synthetic_settings('straight'), *experimental_settings(), rls_settings(),
                        DriverTorqueConfig(.5, .25, 1/32, 1/64, 1/32), True, 'simulated_driver')


@pytest.fixture
def first():
    return next(simulated_stream())[1]


def torque_at(t, clock='clock-A', value=.6):
    components=[]
    # Explicit ideal component fixture; no physical M10 validation claim.
    for name, amount in (('T_sens', value+.4), ('T_EPS', .3), ('T_aligning', .1)):
        declaration=TorqueDeclaration('Nm', POSITIVE_DIRECTION, TORQUE_REFERENCE, BALANCE_EQUATION,
                                      clock, 'fixture-v1/'+name)
        components.append(TorqueInput(Signal(amount, True, t), declaration, t))
    return TorqueFrame(t, clock, *components)


def test_config_and_packet_json_roundtrip(config, first):
    restored=OnlineConfig.from_dict(json.loads(json.dumps(config.as_dict())))
    assert json.dumps(restored.as_dict(), sort_keys=True)==json.dumps(config.as_dict(), sort_keys=True)
    frame=OnlineFrame(first, 'clock-A', calibrated_ay(first), torque_at(0.))
    copy=frame_from_dict(json.loads(json.dumps(frame_to_dict(frame))))
    assert copy==frame
    assert OnlinePipeline(restored).step(copy).driver.hands_on is True


@pytest.fixture(scope='module')
def composed_trace():
    config=OnlineConfig(synthetic_settings('straight'), *experimental_settings(), rls_settings(),
                        DriverTorqueConfig(.5, .25, 1/32, 1/64, 1/32), True, 'simulated_driver')
    online=OnlinePipeline(config)
    legacy=M5ReplayRunner(config.state, config.temporal, config.richness, allow_test_ay_correction=True)
    rls=CorneringRLS(config.state.nominal, config.rls)
    derivative=CorrectedYawDerivative()
    trace=[]
    for _, sample, _unused_scoring in simulated_stream():
        correction=calibrated_ay(sample)
        old=legacy.step(sample, corrected_ay=correction)
        observation,_=aligned_observation(old.m5,derivative.update(old.m5.frame,old.m5.yaw_mode))
        adapted=rls.update(old.m5,observation)
        selected=select_parameters(config.state.nominal,old.m5.frame,old.pipeline.estimate,adapted,
                                   gate_open=old.m5.decision.gate_open)
        result=online.step(OnlineFrame(sample,'clock-A',correction,torque_at(sample.raw.t)))
        assert result.state.correction==old.pipeline.correction
        assert result.state.estimate==old.pipeline.estimate
        assert result.excitation==old.m5 and result.adaptation==adapted and result.parameters==selected
        trace.append(result.as_dict())
    return trace


def test_public_pipeline_preserves_actual_baseline_and_adds_independent_m9(composed_trace):
    assert len(composed_trace)==1501
    assert sum(row['adaptation']['updated'] for row in composed_trace)==538
    assert composed_trace[-1]['parameters']['source']=='adapted_held'
    assert all(row['driver']['hands_on'] is True for row in composed_trace)
    assert all(row['state']['bank_rad'] is None and row['state']['ay_bias_mps2'] is None for row in composed_trace)
    json.dumps(composed_trace,allow_nan=False)


def test_missing_optional_inputs_does_not_stop_state_pipeline(config):
    pipeline=OnlinePipeline(config)
    last=None
    for _,sample,_scoring in simulated_stream():
        last=pipeline.step(OnlineFrame(sample,'clock-A'))
        assert not last.excitation.decision.gate_open and last.adaptation.update_count==0
        assert not last.driver.valid and last.driver.hands_on is None
        assert 'fr_c4_ay_correction_unavailable' in last.prerequisites
    assert last.state.estimate is not None and last.state.estimate.lateral_valid


@pytest.mark.parametrize('actor',['unknown','robot'])
def test_actor_unqualified_does_not_become_human_hands_on(config, first, actor):
    result=OnlinePipeline(replace(config,driver_actor=actor)).step(OnlineFrame(first,'clock-A',torque=torque_at(0.)))
    assert not result.driver.valid and result.driver.hands_on is None
    assert result.driver.blocking_input=='driver_actor_unqualified'


def test_driver_can_work_while_m3_is_waiting_for_initialization(config, first):
    result=OnlinePipeline(config).step(OnlineFrame(first,'clock-A',torque=torque_at(0.)))
    assert result.state.estimate is None and not result.parameters.state_valid
    assert result.driver.valid and result.driver.hands_on is True


@pytest.mark.parametrize('change',[{'t':1.},{'clock_id':'other'}])
def test_wrong_frame_torque_is_unknown_without_dropping_other_modules(config, first, change):
    result=OnlinePipeline(config).step(OnlineFrame(first,'clock-A',torque=replace(torque_at(0.),**change)))
    assert result.driver.hands_on is None and result.driver.blocking_input=='torque_frame_mismatch'
    assert result.state.correction.frame_id==first.raw.frame_id


def test_missing_torque_clears_hysteresis_history(config):
    samples=[sample for _,sample,_ in list(simulated_stream())[:3]]
    pipeline=OnlinePipeline(config)
    assert pipeline.step(OnlineFrame(samples[0],'clock-A',torque=torque_at(0.))).driver.hands_on is True
    assert pipeline.step(OnlineFrame(samples[1],'clock-A')).driver.hands_on is None
    assert pipeline.step(OnlineFrame(samples[2],'clock-A',torque=torque_at(.02,value=.375))).driver.hands_on is None


def test_session_reset_clears_adaptation_and_driver_history(config):
    pipeline=OnlinePipeline(config)
    for _,sample,_ in simulated_stream():
        result=pipeline.step(OnlineFrame(sample,'clock-A',calibrated_ay(sample),torque_at(sample.raw.t)))
        if result.adaptation.update_count:
            break
    first=next(simulated_stream())[1]
    new=replace(first,raw=replace(first.raw,frame_id=FrameId('new-session',0,0)))
    result=pipeline.step(OnlineFrame(new,'new-clock',torque=torque_at(0.,clock='new-clock',value=.375)))
    assert result.reset=='global' and result.adaptation.update_count==0
    assert result.driver.hands_on is None


def test_protocol_failure_requires_explicit_reset(config):
    samples=[sample for _,sample,_ in list(simulated_stream())[:2]]
    pipeline=OnlinePipeline(config)
    pipeline.step(OnlineFrame(samples[0],'clock-A'))
    with pytest.raises(ValueError,match='clock change'):
        pipeline.step(OnlineFrame(samples[1],'new-clock'))
    with pytest.raises(ValueError,match='explicit reset'):
        pipeline.step(OnlineFrame(samples[1],'clock-A'))
    pipeline.reset()
    assert pipeline.step(OnlineFrame(samples[0],'clock-A')).reset=='global'


def test_real_m3_numerical_failure_selects_nominal_but_m9_keeps_working(config, monkeypatch):
    import vde.state_estimator as state_module
    pipeline = OnlinePipeline(config)
    before = None
    for _, sample, _ in simulated_stream():
        cycle = sample.raw.frame_id.cycle_id
        if cycle == 1100:
            before = pipeline.adaptation.result()
            assert before.update_count > 0

            def fail(*args, **kwargs):
                raise FloatingPointError('public API failure probe')

            monkeypatch.setattr(state_module, 'bicycle_step', fail)
        result = pipeline.step(OnlineFrame(sample, 'clock-A', calibrated_ay(sample), torque_at(sample.raw.t)))
        if cycle >= 1100:
            row = result.as_dict()
            assert row['state']['health'] == 'numerical_failure'
            assert row['state']['vy_mps'] is None and not row['state']['valid']
            assert row['parameters']['source'] == 'nominal_fallback'
            nominal = pipeline.config.state.nominal
            assert result.parameters.ratios == (nominal.cf_n_per_rad / nominal.mass_kg,
                                                nominal.cr_n_per_rad / nominal.mass_kg)
            assert result.adaptation.theta == before.theta
            assert result.adaptation.covariance == before.covariance
            assert row['driver']['valid'] and row['driver']['hands_on'] is True


def test_m3_epoch_change_resets_module_histories(config):
    samples = [sample for _, sample, _ in list(simulated_stream())[:2]]
    pipeline = OnlinePipeline(config)
    pipeline.step(OnlineFrame(samples[0], 'clock-A', torque=torque_at(0.)))
    next_sample = replace(samples[1], m3_epoch=1)
    result = pipeline.step(OnlineFrame(next_sample, 'clock-A', torque=torque_at(.01, value=.375)))
    assert result.reset == 'm3_only' and result.adaptation.update_count == 0
    assert result.driver.hands_on is None


def test_unbound_corrected_measurement_cannot_open_adaptation(config, first):
    correction=calibrated_ay(first)
    correction=replace(correction,signal=replace(correction.signal,value=2.))
    result=OnlinePipeline(config).step(OnlineFrame(first,'clock-A',correction))
    assert result.excitation.frame.ay_corr.status.value=='raw'
    assert 'ay_declaration_binding_invalid' in result.prerequisites


@pytest.mark.parametrize('field,value',[('units',{}),('schema','unknown'),('driver_ref',1.)])
def test_packet_schema_rejects_units_and_reference_injection(first, field, value):
    data=frame_to_dict(OnlineFrame(first,'clock-A'))
    data[field]=value
    with pytest.raises(ValueError):
        frame_from_dict(data)


def test_runtime_modules_have_no_benchmark_or_file_reader_dependency():
    import ast
    from pathlib import Path
    for name in ('state_pipeline','excitation_adapter','yaw_derivative','online_pipeline','online_contract','lateral_correction'):
        tree=ast.parse(Path('vde',name+'.py').read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node,ast.ImportFrom):
                assert not (node.module or '').startswith(('benchmarks','script'))
            if isinstance(node,ast.Call) and isinstance(node.func,ast.Name):
                assert node.func.id!='open'


def test_declared_lateral_correction_preserves_raw_time_and_approved_zero(first):
    result=declare_lateral_correction(first,bias_mps2=Signal(.05,True,0.),
                                      gravity_projection_mps2=Signal(0.,True,0.),approved=True,
                                      provenance='fixture-calibration-v1',max_evidence_age_s=.2)
    assert result.reason=='declared' and result.declaration.signal.source_t==first.raw.ay.source_t
    assert result.declaration.signal.value==first.raw.ay.value-.05
    assert result.declaration.correction.information_t==0.


@pytest.mark.parametrize('change,reason',[
    ({'approved':False},'correction_unapproved'),({'bias_mps2':None},'bias_unavailable'),
    ({'gravity_projection_mps2':None},'gravity_unavailable'),
    ({'bias_mps2':Signal(0.,False,0.)},'bias_invalid'),
    ({'bias_mps2':Signal(0.,True,1.)},'bias_future'),
    ({'provenance':'gt:truth'},'correction_provenance_unavailable'),
])
def test_missing_or_unqualified_correction_is_not_zero(first,change,reason):
    data=dict(bias_mps2=Signal(0.,True,0.),gravity_projection_mps2=Signal(0.,True,0.),
              approved=True,provenance='calibration-v1',max_evidence_age_s=.2)
    data.update(change)
    result=declare_lateral_correction(first,**data)
    assert result.declaration is None and result.reason==reason


def test_stale_evidence_and_newer_effective_evidence_are_rejected(first):
    sample = replace(first, raw=replace(first.raw, t=1., ay=Signal(1., True, 1.)))
    data = dict(bias_mps2=Signal(0., True, .79), gravity_projection_mps2=Signal(0., True, 1.),
                approved=True, provenance='calibration-v1', max_evidence_age_s=.2)
    assert declare_lateral_correction(sample, **data).reason == 'bias_stale'
    sample = replace(sample, raw=replace(sample.raw, ay=Signal(1., True, .99)))
    data['bias_mps2'] = Signal(0., True, 1.)
    assert declare_lateral_correction(sample, **data).reason == 'correction_effective_time_mismatch'
