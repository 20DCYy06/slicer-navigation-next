"""Offline identification from post-arbitration demands and MCU body reports.

Seconds on the host clock. The fitted lag includes the observation path. It is
not a braking bound, a command transport constant, or a safety setting.
"""
import argparse
import csv
import json
from pathlib import Path
import math
import numpy as np

from response import elapsed_ticks


def predict(stamps, values, times, lag, tau, gain):
    """Exact response to a delayed zero-order-held input. Initial rest."""
    if (not len(stamps) or len(stamps)!=len(values) or not np.isfinite(stamps).all()
            or not np.isfinite(values).all() or not (np.diff(stamps)>0).all()
            or not np.isfinite(times).all() or not np.all(np.asarray(lag)>=0.)
            or not (tau>0 and gain>0)):
        raise ValueError('bad input clock, command or model')
    change=np.exp(-np.diff(stamps)/tau)
    state=np.zeros(len(values))
    for i,c in enumerate(change):
        state[i+1]=values[i]+c*(state[i]-values[i])
    q=times-lag
    j=np.searchsorted(stamps,q,side='right')-1
    k=j.clip(min=0)
    decay=np.exp(-np.maximum(q-stamps[k],0.)/tau)
    return gain*np.where(j>=0,values[k]+decay*(state[k]-values[k]),0.)


def coast(body,times,delay=.11):
    """Prior coast.check() recurrence at the host sample times."""
    prev=np.searchsorted(body[:,0],times-delay,side='right')-1
    y=np.zeros((len(times),2))
    for i,dt in enumerate(np.diff(times),1):
        v,w=y[i-1]
        x,z=body[prev[i],1:] if prev[i]>=0 else (0.,0.)
        if x==z==0.:
            v=math.copysign(max(0.,abs(v)-dt*(.24+.25*abs(v))),v)
            w=math.copysign(max(0.,abs(w)-dt),w)
        else:
            v+=(min(.51,x)-v)*(1.-math.exp(-dt/.085))
            w+=(z-w)*(1.-math.exp(-dt/.16))
        y[i]=(v,w)
    return y


def fit(samples,axis):
    """Fit two independent first-order responses, only from the specified runs."""
    lags=np.arange(51,dtype=float)[:,None]*.005
    goal=np.concatenate([y[:,axis] for b,t,y in samples])
    best=float('inf')
    for tau in np.arange(5,71,dtype=float)*.005:
        z=np.hstack([predict(b[:,0],b[:,1+axis],t,lags,tau,1.) for b,t,y in samples])
        den=(z*z).sum(axis=1)
        if not np.all(den>0.):
            raise ValueError('unexcited axis')
        gain=(z*goal).sum(axis=1)/den
        loss=np.mean((z*gain[:,None]-goal)**2,axis=1)
        i=int(np.argmin(loss))
        if loss[i]<best:
            best=loss[i]
            chosen=(float(lags[i,0]),float(tau),float(gain[i]))
    return chosen


def command_ages(body, targets):
    """Unique recent matches of changed MCU targets to commanded integer pairs."""
    cmd=np.rint(body[:,1:]*1000)
    tgt=np.rint(targets[:,1:]*1000)
    changed=np.flatnonzero(np.any(np.diff(tgt,axis=0)!=0.,axis=1))+1
    ages=[]
    for i in changed:
        now=targets[i,0]
        left,right=np.searchsorted(body[:,0],[now-.25,now],side='right')
        match=np.flatnonzero(np.all(cmd[left:right]==tgt[i],axis=1))
        if len(match)==1:
            ages.append(now-body[left+match[0],0])
    return np.asarray(ages),len(changed)


def origin(t,y):
    """Integrate measured/predicted twists for diagnostics, assuming planar arcs."""
    dt=np.diff(t)
    v,w=(.5*(y[1:]+y[:-1])).T
    theta=w*dt
    p=np.cumsum(theta)-.5*theta
    ds=v*dt*np.sinc(theta/(2.*np.pi))
    return np.array([ds@np.cos(p), ds@np.sin(p), theta.sum()])
