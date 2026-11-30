"""Simulation-only presentation: point quality/coverage are not learning approval."""
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from vde.simulation_ui_adapter import state_rows as prepared_rows
from . import figures
from .simulation_online import CHANNELS

DEG=180/np.pi
QUALITY={'calibrated':'Calibrated','sensor_filtered':'ECU filtered','sensor_held':'ECU held',
    'stationary_model':'Stationary model','model_estimate':'Model estimate',
    'degraded_model':'Low model support','degraded_uncertainty':'High uncertainty',
    'prediction_only':'Prediction','unavailable':'Unavailable',
    'online_tracking':'Online tracking','online_prediction':'Online prediction'}
WHY={'calibrated':'Level-start calibration; finite bias lease','sensor_filtered':'ECU road slope, causal filter',
    'sensor_held':'Original ECU sample held','stationary_model':'Stationary kinematic constraint',
    'model_estimate':'Conditional nominal rear/inertia model','degraded_model':'Model support incomplete',
    'degraded_uncertainty':'Conditional variance above strict limit','prediction_only':'Bounded low-speed prediction'}


# Targets for the 7 tab (b) outputs, on RMSE in display units (PRD §5). None = not set.
TARGETS={'β':0.3,'v_y':0.05,'φ_b':1.0,'θ_g':0.2,'b_r':0.1,'b_ax':0.05,'b_ay':0.15}


def score(label,rmse,unit,tier):
    """Target and Status cells. Only Reference-tier rows with a set target get Pass / Fail (FR-U3)."""
    target=TARGETS.get(label)
    status=''
    if target is not None and rmse is not None and tier=='Reference':
        status='Pass' if rmse<=target else 'Fail'
    return {'Target':f'≤ {target:g} {unit}' if target is not None else 'Not set','Status':status}


def _reason(q,raw):
    if q in WHY:return WHY[q]
    if 'calibration' in raw or 'ay_calibration' in raw:return 'Awaiting valid level-start calibration'
    if 'projection' in raw:return 'Bank-only projection assumption unavailable'
    if 'protocol' in raw:return 'Frame continuity invalid'
    if 'low_speed' in raw:return 'Low speed; prediction budget unavailable'
    return 'Input or evidence unavailable'


def add_quality_series(fig, row, times, values, quality, reasons, label, source, expiry):
    """Plot published values by quality and leave missing samples blank."""
    values = np.asarray(values, dtype=float)
    available = np.isfinite(values)
    low = available & np.isin(quality, ('degraded_model', 'degraded_uncertainty',
                                        'prediction_only', 'online_prediction'))
    hover = list(zip(quality, reasons, source, expiry))
    template = ('t=%{x:.3f}s<br>%{y:.4f}<br>%{customdata[0]}<br>%{customdata[1]}'
                '<br>source=%{customdata[2]}s<br>lease=%{customdata[3]}s<extra></extra>')
    online_bias = 'online_tracking' in quality or 'online_prediction' in quality
    fig.add_trace(go.Scatter(x=times, y=np.where(low, np.nan, values), name=label+' estimate',
                             mode='lines+markers' if online_bias else 'lines', marker=dict(size=3),
                             line=dict(color='#43c6c1'), connectgaps=False, legendgroup='estimate',
                             customdata=hover, hovertemplate=template, showlegend=row==1), row=row, col=1)
    fig.add_trace(go.Scatter(x=times[low], y=values[low], mode='markers',
                             name='Bias dự báo giữa các cập nhật' if online_bias else 'Tin cậy thấp / dự báo',
                             marker=dict(color='#ffc14d', size=5), legendgroup='low',
                             customdata=[hover[i] for i in np.flatnonzero(low)], hovertemplate=template,
                             showlegend=bool(low.any()) and not any(t.legendgroup=='low' and t.showlegend for t in fig.data)),
                  row=row, col=1)


def state_figures(run,refs):
    groups=(('Vehicle states',(('beta','beta_ref',DEG,'β (°)'),('vy','vy_ref',1.,'v_y (m/s)'),('r','r_ref',DEG,'r (°/s)'))),
        ('Road attitude',(('bank','bank_ref',DEG,'Bank (°)'),('grade','grade_ref',DEG,'Grade (°)'))),
        ('Sensor biases',(('b_r','b_r_ref',DEG,'b_r (°/s)'),('b_ax','b_ax_ref',1.,'b_ax (m/s²)'),('b_ay','b_ay_ref',1.,'b_ay (m/s²)'))),
        ('Corrected lateral acceleration',(('ay_corr','ay_ref',1.,'a_y,corr (m/s²)'),)))
    out=[]
    for title,signals in groups:
        fig=make_subplots(rows=len(signals),cols=1,shared_xaxes=True,vertical_spacing=.09)
        for index,(key,ref,scale,label) in enumerate(signals,1):
            support=run['support'][key]
            add_quality_series(fig, index, run['t'], run[key]*scale, run['quality'][key],
                               support['reason'], label, support['source_t'], support['valid_until_t'])
            if ref in refs:
                fig.add_trace(go.Scatter(x=run['t'],y=refs[ref]*scale,name='Reference',line=dict(color='#ff9370',dash='dash'),
                    legendgroup='reference',showlegend=index==1),row=index,col=1)
            fig.update_yaxes(title_text=label,row=index,col=1)
        fig.update_xaxes(title_text='Original target time (s)',row=len(signals),col=1)
        look=figures._LOOK | dict(margin=dict(l=55,r=20,t=110,b=45),
            legend=dict(orientation='h',y=1.01,yanchor='bottom',font=dict(size=11)))
        fig.update_layout(**look,height=max(330,200*len(signals)),title=dict(text=title,y=.98,yanchor='top',font=dict(size=14)))
        out.append(fig)
    return out


def state_table(run,refs,tiers):
    packet=run['last_packet'];prepared={r['Parameter']:r for r in prepared_rows(packet)};out=[]
    for label,key,ref,scale,unit in (
        ('β','beta','beta_ref',DEG,'°'),('v_y','vy','vy_ref',1.,'m/s'),('r','r','r_ref',DEG,'°/s'),
        ('b_r','b_r','b_r_ref',DEG,'°/s'),('φ_b','bank','bank_ref',DEG,'°'),('θ_g','grade','grade_ref',DEG,'°'),
        ('b_ax','b_ax','b_ax_ref',1.,'m/s²'),('b_ay','b_ay','b_ay_ref',1.,'m/s²'),('a_y,corr','ay_corr','ay_ref',1.,'m/s²')):
        name=CHANNELS[key];q=packet['quality'][name];value=packet['state'][name]
        display=prepared[label]['Estimate'] if label in prepared else value*scale if value is not None else None
        valid=np.isfinite(run[key]);err=None
        if ref in refs:
            common=valid & np.isfinite(refs[ref])
            if common.any():err=float(np.sqrt(np.mean((run[key][common]-refs[ref][common])**2))*scale)
        out.append({'Parameter':label,'Estimate':f'{display:.5g}' if display is not None else 'Unavailable','Unit':unit,
            'Quality':QUALITY[q['quality']],'Coverage %':f'{100*valid.mean():.1f}',
            'RMSE':f'{err:.5g}' if err is not None else '—',**score(label,err,unit,tiers.get(ref)),
            'Reference':tiers.get(ref,'No reference'),
            'Target t':f"{packet['t']:.3f}",'Source t':f"{q['source_t']:.3f}" if q['source_t'] is not None else '—',
            'Information t':f"{q['information_t']:.3f}" if q['information_t'] is not None else '—',
            'Lease until':f"{q['valid_until_t']:.3f}" if q['valid_until_t'] is not None else '—',
            'Reason':_reason(q['quality'],q['reason'])})
    return out


def notice(run,reference_notes=()):
    pieces=[f"Simulation estimates · IMU replay {run['profile'].imu_rate_hz} Hz · M6 LOCKED, 0 updates.",
        'Assumptions: level startup, bank-only IMU, stable calibrated biases and nominal rear/inertia model.',
        'Numbers include conditional/degraded predictions; they do not authorize learning. Coverage includes the whole log and warmup.',
        'Current snapshot and original source/lease times are shown; a calibration lease does not retimestamp a state.']
    pieces.append(f"Native state qualified: {100*np.mean(run['state_valid']):.1f}% of frames; this differs from numerical coverage.")
    if run['start_mode']=='awaiting_level_calibration':
        pieces.append('Log starts moving: bank/AY need a stationary level-start calibration; grade may remain available.')
    pieces.extend(reference_notes)
    return ' '.join(pieces)
