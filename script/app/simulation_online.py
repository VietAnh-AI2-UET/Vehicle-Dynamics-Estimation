"""Raw ego-only file bridge for the reviewed simulation session. No GT I/O."""
import csv
from dataclasses import asdict,replace
from math import isfinite,radians

import numpy as np

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.member_a_adapter import read_ego,read_nominal,simulator_manifest
from vde.bias_removal import Signal
from vde.simulation_session import SimulationProfile,SimulationSession
from vde.simulation_ui_adapter import to_ui_packet


CHANNELS=dict(vy='vy_mps',beta='beta_rad',r='yaw_rate_radps',bank='bank_rad',grade='grade_rad',
    b_r='yaw_bias_radps',b_ax='ax_bias_mps2',b_ay='ay_bias_mps2',ay_corr='ay_corr_mps2')


def ego_frames(path,manifest,nominal,profile,*,hold_ax=False):
    """50Hz replay selects original even IMU sources, never invents timestamps."""
    slope_held=imu_held=None
    with path.open(newline='',encoding='utf-8-sig') as f:
        for sample,row in zip(read_ego(path,manifest,nominal),csv.DictReader(f)):
            raw=sample.raw;k=raw.frame_id.cycle_id
            try:value=float(row['Road slope']) if row['Road slope'] else None
            except ValueError:raise ValueError('Road slope must be numeric or empty') from None
            if value is not None and not isfinite(value):value=None
            if k%2==0:slope_held=(value,raw.t)
            elif value!=slope_held[0]:raise ValueError('Road slope changed outside declared50Hz source update')
            if profile.imu_rate_hz==50:
                if k%2==0:imu_held=(raw.ay,raw.ego.r,raw.ax)
                sample=replace(sample,raw=replace(raw,ay=imu_held[0],
                    ax=imu_held[2] if hold_ax else raw.ax,ego=replace(raw.ego,r=imu_held[1])))
            yield sample,Signal(slope_held[0],slope_held[0] is not None,slope_held[1])


def run_simulation(ego_path,measured_path,nominal_path,source,*,imu_rate_hz=100,bias_comparison=False,integrated=False):
    if integrated and bias_comparison:raise ValueError('select one state backend per replay')
    profile=SimulationProfile(imu_rate_hz=imu_rate_hz)
    base=synthetic_settings('straight')
    manifest=simulator_manifest(session_id=ego_path.stem,coordinate_contract=base.ekf.coordinate_contract,
        vehicle_id='ui-vehicle',nominal_set_id=source)
    nominal=read_nominal(measured_path,nominal_path,manifest)
    frames=list(ego_frames(ego_path,manifest,nominal,profile,hold_ax=bias_comparison or integrated))
    if not frames:raise ValueError('empty simulator ego log')
    settings=replace(base,nominal=nominal.parameters,ekf=replace(base.ekf,yaw_variance=radians(profile.gyro_std_degs)**2))
    session_type=SimulationSession
    if integrated:
        from vde.integrated_state_b import IntegratedSession
        session_type=IntegratedSession
    session=session_type(settings,frames[0][0],clock_id=manifest['session_id'],end_t=frames[-1][0].raw.t,profile=profile)
    biases=None
    if bias_comparison:
        from .bias_online import BiasComparison
        biases=BiasComparison(settings,frames[0][0],manifest['session_id'],frames[-1][0].raw.t)
    values={k:[] for k in CHANNELS};quality={k:[] for k in CHANNELS}
    support={k:{s:[] for s in ('source_t','information_t','valid_until_t','variance','reason')} for k in CHANNELS}
    t=[];native=[];reasons={};last=None
    auxiliary={key:[] for key in ('gyro_corr','ax_corr')} if integrated else {}
    for sample,slope in frames:
        result=session.step(sample,slope);packet=to_ui_packet(result,session.parameters)
        if integrated:
            packet.update(backend='integrated',scope='integrated_online_B_shared_M3_posterior;not_for_M6',
                correction_covariance_kind=result.correction_covariance_kind,
                bias_consumption=result.bias_consumption,
                posterior=dict(state=result.native.state,covariance=result.native.covariance,state_names=result.native.state_names),
                bias_producer=asdict(result.bias_producer),
                auxiliary={key:asdict(getattr(result,key)) for key in auxiliary})
            for key in auxiliary:auxiliary[key].append(getattr(result,key))
        if biases is not None:
            biases.step(sample,slope,session.clock_id,session.parameters)
        # The estimator output is unchanged; this names its actual application.
        packet['scope']='local_simulation_UI;conditional_current_points;not_for_learning'
        assert packet['adaptation']['locked'] and not packet['learning_allowed'] and packet['adaptation']['update_count']==0
        t.append(packet['t']);native.append(packet['native_state_qualified']);last=packet
        reasons[packet['native_reason']]=reasons.get(packet['native_reason'],0)+1
        for key,name in CHANNELS.items():
            v=packet['state'][name];q=packet['quality'][name]
            values[key].append(np.nan if v is None else float(v));quality[key].append(q['quality'])
            for s in support[key]:support[key][s].append(q[s])
    result={k:np.asarray(v,dtype=float) for k,v in values.items()};n=len(t);p=nominal.parameters
    result.update(t=np.asarray(t),state_valid=np.asarray(native,dtype=bool),backend='simulation',
        quality=quality,support=support,last_packet=last,profile=profile,
        gate=np.zeros(n,dtype=bool),updated=np.zeros(n,dtype=bool),update_count=0,m6_locked=True,
        cf_m=np.full(n,p.cf_n_per_rad/p.mass_kg),cr_m=np.full(n,p.cr_n_per_rad/p.mass_kg),
        K_us=np.full(n,(p.lr_m/(p.cf_n_per_rad/p.mass_kg)-p.lf_m/(p.cr_n_per_rad/p.mass_kg))/(p.lf_m+p.lr_m)),
        fallback=np.ones(n,dtype=bool),T_driver=np.full(n,np.nan),hands_on=np.full(n,np.nan),
        reasons=[('simulation_M6_locked',n)],state_reasons=reasons,
        start_mode='level_startup' if frames[0][0].raw.ego.standstill.value is True else 'awaiting_level_calibration',
        driver_reason='no declared torque components/driver actor in raw simulator export')
    if biases is not None:
        result['backend']='bias_comparison'
        result['research_biases']=biases.collected()
    if integrated:
        result.update(backend='integrated',auxiliary=auxiliary,start_mode='joint_online_information_warmup',
            reasons=[('integrated_M6_locked',n)])
    return result
