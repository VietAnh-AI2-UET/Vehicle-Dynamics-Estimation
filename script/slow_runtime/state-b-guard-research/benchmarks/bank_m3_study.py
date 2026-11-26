"""Frozen opt-in M3 bank/runtime study; runtime capture precedes GT scoring."""
import argparse
from collections import Counter
import csv
from dataclasses import asdict, replace
import hashlib
import json
from math import degrees, radians, sqrt
from pathlib import Path
import sys

import numpy as np

from vde.bank_aware_m3 import (BankAwareM3Runtime, BankM3Config, GravityProjectionEvidence,
                               ImuNoiseEvidence)
from vde.bias_removal import Signal
from vde.lateral_calibration import LevelPadEvidence, SensorBinding
from vde.state_b_robustness import StartupNoiseContract
from vde.state_pipeline import PipelineRunner
from .m3_end_to_end import synthetic_settings
from . import bank_m3_io as READER

ROOT = Path(__file__).resolve().parents[3]
OLD = ROOT/'data/develop-be6fb93-eval-20261117'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')


def write_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)


def contracts(first, until, noise=None):
    noise = noise or dict(yaw_rate_degs=.05, ay=.05, speed_kmh=.1)
    binding = SensorBinding.from_sample(first, 'research-bank-clock')
    speed = StartupNoiseContract(binding, 0., until, noise['speed_kmh']/3.6,
        noise['speed_kmh']/3.6, 0., 'declared-A:white-speed-noise')
    pad = LevelPadEvidence(binding, 'acquisition:designated-level-startup', 0., 0., 4.5, until,
                           True, 'acquisition-plan:independently-designated-level-pad')
    imu = ImuNoiseEvidence(binding, 0., until, radians(noise['yaw_rate_degs'])**2,
        noise['ay']**2, float(noise.get('gyro_ay_rho',0.)*radians(noise['yaw_rate_degs'])*noise['ay']),
        'white_distinct_source_times', 'reviewed-A:declared-IMU-noise')
    projection = GravityProjectionEvidence(binding, 0., until,
        'bank_only_specific_force_matches_lateral_force_gravity', True,
        'reviewed-A:vehicle-and-IMU-bank-only-force-law')
    return speed, pad, imu, projection


def inputs(directory, name):
    settings = synthetic_settings('straight')
    settings = replace(settings, nominal=READER.nominal(directory/'vehicle-measured.csv'),
                       ekf=replace(settings.ekf, yaw_variance=radians(.05)**2))
    samples = list(READER.samples(directory/(name+'-ego.csv'), 'bank-study:'+name,
                                  settings.ekf.coordinate_contract))
    return settings, samples


def capture(settings, samples, profile, *, fault=None, noise=None):
    """No GT/reference argument, import or read in this runtime capture."""
    speed, pad, imu, projection = contracts(samples[0], samples[-1].raw.t, noise)
    config = BankM3Config(use_bank_force=profile != 'joint_planar_ablation',
                          guard_motion=profile != 'joint_no_launch_guard')
    if profile == 'planar_common_calibration':
        from .bank_m3_matched import PlanarMatchedCalibration
        runner = PlanarMatchedCalibration(settings,speed,pad=pad,noise=imu,projection=projection)
    else:
        runner = PipelineRunner(settings) if profile == 'legacy_declared_r' else BankAwareM3Runtime(settings, speed, config)
    if samples[0].raw.ego.standstill.value is not True and profile == 'legacy_declared_r':
        runner = PipelineRunner(replace(settings, start_mode='immediate'))
    if fault == 'missing_level': pad = None
    if fault == 'missing_projection': projection = None
    if fault == 'missing_noise': imu = None
    if fault == 'expire': pad = replace(pad, bias_valid_until_t=18.)
    if fault == 'wrong_projection_clock': projection = replace(projection, binding=replace(projection.binding, clock_id='other'))
    if fault == 'wrong_noise_epoch': imu = replace(imu, binding=replace(imu.binding, sensor_epoch=99))
    if fault == 'temporally_correlated_unmodelled': imu = replace(imu, temporal_model='unknown_correlated')
    rows = []; certificates = {}; revoked = False; delivered = []; held = None
    for original in samples:
        s = original
        if fault == 'revoke' and s.raw.t >= 18. and not revoked and profile != 'legacy_declared_r':
            runner.revoke_calibration('acquisition:service-revocation'); revoked = True
        if fault == 'missing_ay' and 18. <= s.raw.t < 19.:
            s = replace(s, raw=replace(s.raw, ay=Signal(None, False, s.raw.ay.source_t)))
        if fault == 'hidden_bias_step' and s.raw.t >= 18.:
            s = replace(s, raw=replace(s.raw, ay=replace(s.raw.ay, value=s.raw.ay.value+.3)))
        if fault == 'hidden_roll_projection' and s.raw.t >= 18.:
            s = replace(s, raw=replace(s.raw, ay=replace(s.raw.ay, value=float(s.raw.ay.value+9.81*np.sin(radians(2.))))))
        if fault == 'm3_reset' and s.raw.t >= 18.:
            s = replace(s, m3_epoch=1)
        if fault == 'hold_imu_50hz':
            if s.raw.frame_id.cycle_id % 2 == 0:
                held = (s.raw.ego.r, s.raw.ay)
            s = replace(s,raw=replace(s.raw,ay=held[1],ego=replace(s.raw.ego,r=held[0])))
        delivered.append(asdict(s))
        base = dict(t=s.raw.t, session=s.raw.frame_id.session_id, sensor_epoch=s.raw.frame_id.sensor_epoch,
                    cycle=s.raw.frame_id.cycle_id, m3_epoch=s.m3_epoch, ay_source_t=s.raw.ay.source_t,
                    yaw_source_t=s.raw.ego.r.source_t)
        if profile in ('legacy_declared_r','planar_common_calibration'):
            out = runner.step(s); e = out.estimate
            valid = bool(e and e.lateral_valid and e.yaw_bias_valid)
            base.update(valid=valid, reason=e.reason if e else 'waiting_for_initialization',
                vy=e.vy_mps if valid else None, beta=e.sideslip_rad if valid else None,
                yaw=e.yaw_rate_radps if valid else None, bank=None, gravity=None,
                corrected_ay=None, correction_variance=None, covariance=None,
                contract_reason=None, motion_reason=None, calibration_id=None,
                calibration_information_t=None, calibration_support_end_t=None,
                bias_source_t=None, gyro_bias_source_t=None, gravity_information_t=None,
                information_t=e.information_t if e else None, valid_until_t=None,
                updates='r' if e and e.yaw_update_used else '', nis=e.nis if e else None,
                correction_covariance=None, ay_bias=None, gyro_bias=e.total_yaw_bias_radps if e else None)
        else:
            out = runner.step(s, clock_id='research-bank-clock', level_evidence=pad,
                              imu_noise=imu, projection=projection)
            if out.calibration_id and out.calibration_id not in certificates:
                certificates[out.calibration_id] = dict(bias=asdict(out.ay_bias),
                    gyro_bias=asdict(out.gyro_bias), information_t=out.calibration_information_t,
                    support_end_t=out.calibration_support_end_t, valid_until_t=out.valid_until_t,
                    provenance=out.provenance)
            base.update(valid=out.valid, reason=out.reason, vy=out.vy_mps, beta=out.beta_rad,
                yaw=out.yaw_rate_radps, bank=out.bank_rad, gravity=out.gravity_mps2,
                corrected_ay=out.corrected_ay.signal.value if out.corrected_ay else None,
                correction_variance=out.corrected_ay_variance, covariance=out.covariance,
                contract_reason=out.contract_reason, motion_reason=out.motion_reason,
                calibration_id=out.calibration_id, calibration_information_t=out.calibration_information_t,
                calibration_support_end_t=out.calibration_support_end_t,
                bias_source_t=out.ay_bias.source_t if out.ay_bias else None,
                gyro_bias_source_t=out.gyro_bias.source_t if out.gyro_bias else None,
                gravity_information_t=out.gravity_information_t, information_t=out.information_t,
                valid_until_t=out.valid_until_t, updates='|'.join(out.imu_updates), nis=out.nis,
                correction_covariance=out.correction_joint_covariance,
                ay_bias=out.ay_bias.value if out.ay_bias else None,
                gyro_bias=out.gyro_bias.value if out.gyro_bias else None)
        rows.append(base)
    return rows, dict(config=asdict(config), input_sha256=hashlib.sha256(
        json.dumps(delivered, sort_keys=True).encode()).hexdigest(),
        certificates=certificates, startup_noise=asdict(speed), pad=asdict(pad) if pad else None,
        imu=asdict(imu) if imu else None, projection=asdict(projection) if projection else None,
        runtime_sources={str(p):sha(p) for p in (Path(__file__).parents[1]/'vde').glob('*.py')},
        input_policy='Only ego, measured, preexisting nominal and independent acquisition/sensor contracts')


def error(values):
    return dict(n=len(values), rmse=sqrt(sum(v*v for v in values)/len(values)) if values else None,
                mean=sum(values)/len(values) if values else None)


def metrics(rows, refs, start=0.):
    pairs = [(r, f) for r, f in zip(rows, refs) if r['t'] >= start]
    valid = [(r, f) for r, f in pairs if r['valid']]
    bank = [(r, f) for r, f in pairs if r['bank'] is not None]
    result = dict(frames=len(pairs), valid=len(valid), coverage=len(valid)/len(pairs) if pairs else None,
        vy=error([r['vy']-float(f['vy_ref']) for r,f in valid]),
        beta_deg=error([degrees(r['beta']-float(f['beta_ref'])) for r,f in valid]),
        bank_deg=error([degrees(r['bank']-float(f['bank_ref'])) for r,f in bank]),
        reasons=dict(Counter(r['reason'] for r,f in pairs)),
        correction_coverage=sum(r['corrected_ay'] is not None for r,f in pairs)/len(pairs) if pairs else None)
    if valid and any(r['covariance'] is not None for r,f in valid):
        result['conditional_2sigma_vy_fraction'] = sum(abs(r['vy']-float(f['vy_ref'])) <= 2*sqrt(r['covariance'][0][0]) for r,f in valid)/len(valid)
    return result


def paired(base, candidate, refs, start=0.):
    common = [(a,b,f) for a,b,f in zip(base,candidate,refs) if a['t']>=start and a['valid'] and b['valid']]
    return dict(n=len(common),
        base_vy=error([a['vy']-float(f['vy_ref']) for a,b,f in common]),
        candidate_vy=error([b['vy']-float(f['vy_ref']) for a,b,f in common]),
        base_beta_deg=error([degrees(a['beta']-float(f['beta_ref'])) for a,b,f in common]),
        candidate_beta_deg=error([degrees(b['beta']-float(f['beta_ref'])) for a,b,f in common]))


def run_case(output, directory, name, *, profiles=None, fault=None, start=0., noise=None):
    settings, samples = inputs(directory, name)
    profiles = profiles or ('legacy_declared_r', 'joint_planar_ablation', 'joint_bank')
    captures = {}; metadata = {}
    for profile in profiles:
        captures[profile], metadata[profile] = capture(settings, samples, profile, fault=fault, noise=noise)
        write_rows(output/(profile+'.csv'), captures[profile])
        dump(output/(profile+'-metadata.json'), metadata[profile])
    # Runtime captures complete before this first GT/truth scoring read.
    refs = READER.scoring_references(directory, name)
    assert all(r['t'] == float(f['t']) for rows in captures.values() for r,f in zip(rows,refs))
    result = dict(profiles={p:dict(all=metrics(rows,refs),post_launch=metrics(rows,refs,12.),
                                  evaluation=metrics(rows,refs,start)) for p,rows in captures.items()},
        paired={p:paired(captures[profiles[0]],rows,refs,start) for p,rows in captures.items()},
        scoring_start=start, fault=fault)
    dump(output/'results.json',result)
    for p,s in result['profiles'].items():
        print(name, fault, p, 'coverage',round(s['all']['coverage'],4),
              'vy',s['evaluation']['vy']['rmse'],'bank',s['evaluation']['bank_deg']['mean'],flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--dataset', choices=('integration_flat','integration_bank','integration_cf_drop','straight','circle','step_steer','sine_sweep','slow_ramp'), default='integration_bank')
    parser.add_argument('--fault')
    args = parser.parse_args(); args.output.mkdir(parents=True, exist_ok=False)
    run_case(args.output, OLD/'datasets'/args.dataset, args.dataset, fault=args.fault,
             start=20. if args.dataset in ('integration_bank','integration_cf_drop') else 12.)


if __name__ == '__main__':
    main()
