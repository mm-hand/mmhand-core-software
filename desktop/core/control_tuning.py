"""Offline sine and reversal metrics for the adaptive bench.

职责：从录制数据估计正弦相位和换向延迟。
禁止依赖：禁止访问设备或写入运行参数。
"""
import math

import numpy as np


def sine_metrics(samples, frequency, discard_s=0):
    rows=[s for s in samples if s['t']>=discard_s]
    if len(rows)<10 or frequency<=0:
        return dict(valid=False,reason='insufficient sine data')
    t=np.array([r['t'] for r in rows]); w=2*math.pi*frequency
    design=np.column_stack((np.sin(w*t),np.cos(w*t),np.ones(len(t))))
    q=np.array([r['q'] for r in rows]); target=np.array([r['target'] for r in rows])
    actual=np.linalg.lstsq(design,q,rcond=None)[0]
    reference=np.linalg.lstsq(design,target,rcond=None)[0]
    amp=math.hypot(*reference[:2])
    if amp<.01: return dict(valid=False,reason='no reference excitation')
    phase=(math.atan2(reference[1],reference[0])-math.atan2(actual[1],actual[0])+math.pi)%(2*math.pi)-math.pi
    actual_amp=math.hypot(*actual[:2])
    residual=float(np.sqrt(np.mean((q-design@actual)**2)))
    identifiable=actual_amp>=.15 and actual_amp>=2*residual
    return dict(valid=True,amplitude_ratio=math.hypot(*actual[:2])/amp,
                phase_identifiable=identifiable,
                phase_lag_deg=math.degrees(phase) if identifiable else None,
                phase_delay_s=phase/w if identifiable else None,
                harmonic_residual_rmse_deg=residual)


def reversal_metrics(samples, frequency, threshold=.2):
    if not samples or frequency<=0: return dict(valid=False,events=[])
    t=np.array([r['t'] for r in samples]); q=np.array([r['q'] for r in samples])
    refs=np.array([r['target'] for r in samples]); turns=[]; previous=0
    for i,delta in enumerate(np.diff(refs),1):
        direction=1 if delta>.001 else -1 if delta<-.001 else 0
        if direction and previous and direction!=previous: turns.append((i,direction))
        if direction: previous=direction
    events=[]
    for index,(start,direction) in enumerate(turns):
        end=turns[index+1][0] if index+1<len(turns) else len(t)
        if t[end-1]-t[start]<.1: continue
        if index+1==len(turns) and t[end-1]-t[start]<.95/(2*frequency): continue
        peak=float(t[start]); half=t[end-1]-peak
        response=None
        anchor=q[start]
        for i in range(start,end):
            anchor=min(anchor,q[i]) if direction>0 else max(anchor,q[i])
            sustained=int(np.searchsorted(t,t[i]+.03))
            if sustained<end and np.all(direction*(q[i:sustained+1]-anchor)>=threshold):
                response=float(t[i]); break
        compensation=next((r['t'] for r in samples[start:] if r['t']<peak+half
                           and any(abs(v)>0 for v in r.get('components',{}).get('reversal_counts',[]))),None)
        events.append(dict(direction=direction,target_reversal_s=peak,response_s=response,
                           delay_s=response-peak if response is not None else None,
                           compensation_start_s=compensation,
                           compensation_delay_s=response-compensation if response is not None and compensation is not None else None))
    delays=[e['delay_s'] for e in events if e['delay_s'] is not None]
    by_direction={}
    for direction in (-1,1):
        selected=[e for e in events if e['direction']==direction]
        valid=[e['delay_s'] for e in selected if e['delay_s'] is not None]
        by_direction[str(direction)]=dict(events=len(selected),missed=sum(e['delay_s'] is None for e in selected),
            median_s=float(np.median(valid)) if valid else None,p95_s=float(np.percentile(valid,95)) if valid else None)
    return dict(valid=bool(delays),events=events,missed=sum(e['delay_s'] is None for e in events),
                by_direction=by_direction,
                median_s=float(np.median(delays)) if delays else None,
                p95_s=float(np.percentile(delays,95)) if delays else None)
