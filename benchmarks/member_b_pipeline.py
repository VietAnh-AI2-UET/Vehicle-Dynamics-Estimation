"""Unified Member B API demo, declared packet replay and separate offline score.

The M9 demo is an arithmetic/interface fixture, not Member A M10 evidence.
The state demo reuses the existing independent 5A plant and known calibration.
"""

import argparse
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path

from .driver_torque_scoring import score_driver
from .member_a_adapter import read_ego, read_nominal
from .m3_end_to_end import synthetic_settings
from .m5_m10_replay import experimental_settings
from .m6_demo import rls_settings
from .m6_integrated_simulation import simulated_stream
from vde.bias_removal import Signal
from vde.driver_torque import (
    BALANCE_EQUATION, POSITIVE_DIRECTION, TORQUE_REFERENCE,
    DriverTorqueConfig, TorqueDeclaration, TorqueFrame, TorqueInput,
)
from vde.lateral_correction import declare_lateral_correction
from vde.online_contract import frame_from_dict, frame_to_dict
from vde.online_pipeline import OnlineConfig, OnlineFrame, OnlinePipeline
from vde.state_pipeline import PipelineSettings


def _json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False)+'\n', encoding='utf-8')


def _read_json(path):
    def reject(value):
        raise ValueError('nonfinite JSON literal: '+value)
    return json.loads(Path(path).read_text(encoding='utf-8'), parse_constant=reject)


def _lines(path):
    with Path(path).open(encoding='utf-8') as stream:
        for line in stream:
            if line.strip():
                def reject(value):
                    raise ValueError('nonfinite JSON literal: '+value)
                yield json.loads(line, parse_constant=reject)


def _write_lines(path, records):
    with Path(path).open('w', encoding='utf-8', newline='\n') as stream:
        for record in records:
            stream.write(json.dumps(record, sort_keys=True, allow_nan=False)+'\n')


def experimental_config(state, *, corrections=False, actor='unknown'):
    """Named experiment profile only; real application must supply its config."""
    return OnlineConfig(state, *experimental_settings(), rls_settings(),
                        DriverTorqueConfig(.5, .25, 1/32, 1/64, 1/32), corrections, actor)


def run_packets(frames, config, path):
    pipeline=OnlinePipeline(config)
    counts=Counter()
    prerequisites=Counter()

    def records():
        for frame in frames:
            result=pipeline.step(frame)
            row=result.as_dict()
            counts['frames']+=1
            counts['state_valid']+=int(row['state']['valid'])
            counts['m6_updates']+=int(row['adaptation']['updated'])
            counts['driver_valid']+=int(row['driver']['valid'])
            counts['hands_on_unknown']+=int(row['driver']['hands_on'] is None)
            counts['nominal_fallback']+=int(row['parameters']['fallback_active'])
            prerequisites.update(result.prerequisites)
            yield row

    _write_lines(path, records())
    if not counts['frames']:
        raise ValueError('empty input stream')
    return dict(counts=dict(counts), prerequisites=dict(prerequisites), config=config.as_dict())


def _torque_fixture(sample, clock_id):
    # Exact arithmetic fixture only: the total below is constructed from
    # scripted components, not a physical sensor or independent plant model.
    t=sample.raw.t
    on=4. <= t < 8. or 12. <= t < 16.
    driver=.6 if 4. <= t < 8. else -.6 if 12. <= t < 16. else 0.
    held_eps_t=round((sample.raw.frame_id.cycle_id//2)*.02, 8)
    components=[]
    for name,value,source_t in (('T_sens',driver+.4,t),('T_EPS',.3,held_eps_t),('T_aligning',.1,t)):
        declaration=TorqueDeclaration('Nm',POSITIVE_DIRECTION,TORQUE_REFERENCE,BALANCE_EQUATION,
                                      clock_id,'arithmetic-fixture-v1/'+name)
        components.append(TorqueInput(Signal(value,True,source_t),declaration,source_t))
    return TorqueFrame(t,clock_id,*components),dict(t=t,hands_on_ref=on,T_driver_ref=driver)


def demo(output):
    config=experimental_config(synthetic_settings('straight'),corrections=True,actor='simulated_driver')
    frames, references=[],[]
    for _,sample,_unused_scoring in simulated_stream():
        correction=declare_lateral_correction(
            sample,bias_mps2=Signal(.05,True,sample.raw.ay.source_t),
            gravity_projection_mps2=Signal(0.,True,sample.raw.ay.source_t),approved=True,
            provenance='fixture:flat-road-known-calibration-v1',max_evidence_age_s=.2,
        )
        torque,reference=_torque_fixture(sample,'fixture-clock-v1')
        frames.append(OnlineFrame(sample,'fixture-clock-v1',correction.declaration,torque))
        references.append(reference)
    _json(output/'config.json',config.as_dict())
    _write_lines(output/'frames.jsonl',(frame_to_dict(frame) for frame in frames))
    runs=dict(complete=run_packets(frames,config,output/'outputs.jsonl'))
    runs['missing_optional']=run_packets((replace(frame,corrected_ay=None,torque=None) for frame in frames),
                                         config,output/'missing-optional.jsonl')
    reference_manifest=dict(schema='VDE_DRIVER_REFERENCE_V1',role='scoring_only',source_kind='arithmetic_fixture',
                            clock_id='fixture-clock-v1',session_id=frames[0].ego.raw.frame_id.session_id,
                            events=[dict(t=0.,state=False),dict(t=4.,state=True),dict(t=8.,state=False),dict(t=12.,state=True)])
    _write_lines(output/'fixture-references.jsonl',references)
    _json(output/'fixture-reference-manifest.json',reference_manifest)
    score=score_driver(list(_lines(output/'outputs.jsonl')),references,reference_manifest)
    _json(output/'fixture-score.json',score)
    if (runs['complete']['counts']['m6_updates']!=538 or runs['complete']['counts']['driver_valid']!=1501
            or runs['missing_optional']['counts']['m6_updates']!=0
            or runs['missing_optional']['counts']['hands_on_unknown']!=1501
            or score['acceptance']!='not_evaluable'):
        raise RuntimeError('composed baseline invariants did not hold')
    return dict(schema='VDE_MEMBER_B_RUN_V1',status='completed',runs=runs,
                scope='COMPOSITION_DEMO_M9_ARITHMETIC_FIXTURE_NOT_M10_ACCEPTANCE',
                pending=['bank/grade/acceleration-bias estimation','independent M10 torque/reference handoff',
                         'causal source/availability metadata for general M12 logs','accuracy and ECU qualification'])


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    commands=parser.add_subparsers(dest='command',required=True)
    command=commands.add_parser('demo')
    command.add_argument('--output',type=Path,required=True)
    command=commands.add_parser('replay',help='declared normalized JSONL packets, no scoring inputs')
    command.add_argument('--input',type=Path,required=True)
    command.add_argument('--config',type=Path,required=True)
    command.add_argument('--output',type=Path,required=True)
    command=commands.add_parser('member-a',help='reviewed raw M10 export; optional unavailable channels stay unknown')
    for name in ('ego','measured','nominal','manifest','settings','output'):
        command.add_argument('--'+name,type=Path,required=True)
    command=commands.add_parser('score',help='offline reference sidecars; never enter runtime')
    for name in ('outputs','references','manifest','output'):
        command.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args(argv)
    try:
        args.output.mkdir(parents=True,exist_ok=False)
    except OSError as error:
        parser.exit(2,f'Output directory must be new: {error}\n')
    try:
        if args.command=='demo':
            result=demo(args.output)
        elif args.command=='score':
            result=score_driver(list(_lines(args.outputs)),list(_lines(args.references)),_read_json(args.manifest))
        else:
            if args.command=='replay':
                config=OnlineConfig.from_dict(_read_json(args.config))
                frames=(frame_from_dict(data) for data in _lines(args.input))
            else:
                manifest=_read_json(args.manifest)
                state=PipelineSettings.from_dict(_read_json(args.settings))
                nominal=read_nominal(args.measured,args.nominal,manifest)
                if state.nominal!=nominal.parameters or state.ekf.coordinate_contract!=manifest['coordinate_contract']:
                    raise ValueError('settings must match declared nominal and coordinates')
                config=experimental_config(state)
                frames=(OnlineFrame(sample,manifest['session_id']) for sample in read_ego(args.ego,manifest,nominal))
            run=run_packets(frames,config,args.output/'outputs.jsonl')
            result=dict(schema='VDE_MEMBER_B_RUN_V1',status='completed',run=run)
        _json(args.output/'summary.json',result)
    except (ValueError,TypeError,KeyError,OSError,RuntimeError,AttributeError) as error:
        _json(args.output/'error.json',dict(status='failed',error=str(error)))
        parser.exit(2,f'Member B pipeline failed: {error}\n')
    print(json.dumps(dict(summary=str((args.output/'summary.json').resolve()))))
    return result


if __name__=='__main__':
    main()
