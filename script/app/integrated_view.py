"""Authoritative integrated B outputs, with their actual producer/consumer roles."""
import json

import numpy as np
import plotly.graph_objects as go
from dash import html
from plotly.subplots import make_subplots

from . import figures, simulation_view
from .simulation_online import CHANNELS

DEG = 180 / np.pi


def _value(v):
    return f'{v:.5g}' if v is not None else '—'


def state_figures(run, refs):
    plots = simulation_view.state_figures(run, refs)
    continuous = run['backend'] == 'continuous'
    mode = 'Continuous B' if continuous else 'Integrated B'
    for fig in plots:
        fig.update_layout(title_text=f'{mode}: {fig.layout.title.text}')
    if continuous:
        plots[0].update_layout(height=640, margin=dict(l=55,r=20,t=120,b=45))
    gyro = run['auxiliary']['gyro_corr']
    plots[0].add_trace(go.Scatter(x=run['t'], y=[p.value * DEG if p.available else None for p in gyro],
        name='Gyro − online b_r (diagnostic)', line=dict(color='#b59cf6', dash='dot'),
        connectgaps=False), row=3, col=1)
    for row, key, scale in ((1, 'b_r', DEG), (2, 'b_ax', 1.), (3, 'b_ay', 1.)):
        std = np.array([np.sqrt(v) * scale if v is not None else np.nan for v in run['support'][key]['variance']])
        values = run[key] * scale
        plots[2].add_trace(go.Scatter(x=run['t'], y=values - 2 * std, line=dict(width=0),
            showlegend=False, hoverinfo='skip', connectgaps=False), row=row, col=1)
        plots[2].add_trace(go.Scatter(x=run['t'], y=values + 2 * std, line=dict(width=0),
            fill='tonexty', fillcolor='rgba(67,198,193,.14)', name='Conditional ±2σ',
            showlegend=row == 1, hoverinfo='skip', connectgaps=False), row=row, col=1)
    plots[2].update_layout(height=640, title_text=f'{mode}: online sensor biases')
    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, vertical_spacing=.15)
    for row, key, ref, label in ((1, 'ay_corr', 'ay_ref', 'a_y,corr (m/s²)'),
                                (2, 'ax_corr', 'ax_ref', 'a_x,corr (m/s²)')):
        if key in run:
            support = run['support'][key]
            simulation_view.add_quality_series(fig, row, run['t'], run[key], run['quality'][key],
                                               support['reason'], label, support['source_t'], support['valid_until_t'])
        else:
            points = run['auxiliary'][key]
            simulation_view.add_quality_series(fig, row, run['t'], [p.value if p.available else None for p in points],
                                               [p.quality for p in points], [p.reason for p in points], label,
                                               [p.source_t for p in points], [p.valid_until_t for p in points])
        if ref in refs:
            fig.add_trace(go.Scatter(x=run['t'], y=refs[ref], name='Reference',
                line=dict(color='#ff9370', dash='dash'), legendgroup='reference', showlegend=row == 1), row=row, col=1)
        fig.update_yaxes(title_text=label, row=row, col=1)
    fig.update_xaxes(title_text='Original target time (s)', row=2, col=1)
    fig.update_layout(**(figures._LOOK | dict(margin=dict(l=65, r=20, t=80, b=45),
        legend=dict(orientation='h', y=1.01, yanchor='bottom', font=dict(size=11)))),
        title=dict(text=f'{mode}: corrected acceleration', font=dict(size=14)), height=640)
    plots[3] = fig
    return plots


def state_table(run, refs, tiers):
    packet = run['last_packet']
    prepared = simulation_view.state_table(run, refs, tiers)
    keys = ('beta', 'vy', 'r', 'b_r', 'bank', 'grade', 'b_ax', 'b_ay', 'ay_corr')
    rows = []
    for old, key in zip(prepared, keys):
        q = packet['quality'][CHANNELS[key]]
        method = 'Joint M3 posterior'
        if key == 'grade': method = 'ECU slope → angle → LPF'
        if key == 'b_r': method = 'Accepted gyro/wheel bias KF'
        if key == 'b_ax': method = 'AX bias from standstill or speed and ECU grade'
        scale = DEG if key in ('beta', 'r', 'bank', 'grade', 'b_r') else 1.
        details = dict(frame_id=packet['frame_id'], m3_epoch=packet['m3_epoch'], clock_id=packet['clock_id'],
            quality=q, bias_consumption=packet['bias_consumption'], assumptions=packet['assumptions'],
            correction_covariance_kind=packet['correction_covariance_kind'],
            correction_covariance_bound=packet['correction_covariance'],
            posterior=packet['posterior'], learning_allowed=False, M6_locked=True)
        if 'continuity' in packet:details['continuity']=packet['continuity']
        rows.append(dict(Parameter=old['Parameter'], Estimate=old['Estimate'],
            **{'Std (1σ)': _value(np.sqrt(q['variance']) * scale) if q['variance'] is not None else '—'},
            Unit=old['Unit'], Method=method, **{k: old[k] for k in ('Quality', 'Coverage %', 'RMSE', 'Target', 'Status', 'Reference',
                'Target t', 'Source t', 'Information t', 'Lease until')}, Reason=q['reason'],
            Contract=html.Details([html.Summary('Sources / consumption'), html.Pre(json.dumps(details, indent=2))])))
    for key, label, ref, scale, unit in (('gyro_corr', 'gyro − b_r', 'r_ref', DEG, '°/s'),
                                        ('ax_corr', 'a_x,corr', 'ax_ref', 1., 'm/s²')):
        points = run['auxiliary'][key]
        p = points[-1]
        values = np.array([v.value if v.available else np.nan for v in points])
        good = np.isfinite(values)
        common = good & np.isfinite(refs[ref]) if ref in refs else np.zeros(len(values), dtype=bool)
        rmse = np.sqrt(np.mean((values[common] - refs[ref][common]) ** 2)) * scale if common.any() else None
        rows.append(dict(Parameter=label, Estimate=_value(p.value * scale) if p.available else 'Unavailable',
            **{'Std (1σ)': _value(np.sqrt(p.variance) * scale) if p.available else '—'}, Unit=unit,
            Method='Diagnostic; not fused into M3' if key == 'gyro_corr' else 'Online b_ax + ECU grade correction',
            Quality=p.quality, **{'Coverage %': f'{100 * good.mean():.1f}', 'RMSE': _value(rmse),
                **simulation_view.score(label, rmse, unit, tiers.get(ref)), 'Reference': tiers.get(ref, 'No reference'), 'Target t': f"{packet['t']:.3f}",
                'Source t': _value(p.source_t), 'Information t': _value(p.information_t),
                'Lease until': _value(p.valid_until_t)}, Reason=p.reason,
            Contract=html.Details([html.Summary('Sources / consumption'), html.Pre(json.dumps(dict(
                evidence=p.evidence, covariance_kind='unknown_correlation_upper_bound', learning_allowed=False), indent=2))])))
    return rows


def notice(run, reference_notes=()):
    extra=[]
    mode='Integrated online B'
    if run['backend']=='continuous':
        mode='Continuous online B'
        extra=['Rejected short wheel samples use prediction for at most 60 ms; measurements remain rejected.',
            'Large/sustained faults stay unavailable. Nominal-model contradiction latches until a new epoch/session.',
            'The original-observer monitor shares input signals: it is a diagnostic, not independent evidence.']
    return ' '.join(extra+[
        f"{mode} · IMU {run['profile'].imu_rate_hz} Hz · M6 LOCKED, 0 updates.",
        'b_ay is part of the same joint posterior as vy/r/gravity/bank and is used in ay_corr; these are current runtime outputs.',
        'b_r corrects gyro for diagnostics; M3 yaw uses wheel/model information. That corrected gyro is not fused as a second independent wheel-based aid.',
        'b_ax is used in a_x,corr. Grade remains ECU Road slope converted and filtered (not independent grade identification).',
        'Conditional on nominal Cf/Cr/Iz, reviewed M10 track/wheel/noise laws and bank-only projection; hidden violations may remain undetected.',
        'Correction uncertainties are conservative upper bounds for unknown raw/posterior correlation. Bias bands are conditional ±2σ, not calibrated 95% accuracy.',
        f"Native state qualified: {100 * np.mean(run['state_valid']):.1f}% of frames; numerical coverage also includes degraded/prediction points.",
        'Gaps remain unavailable. Coverage includes whole-log warmup/predictions; model/bias drift can reduce coverage or accuracy. Earlier baselines remain selectable.',
        *reference_notes])
