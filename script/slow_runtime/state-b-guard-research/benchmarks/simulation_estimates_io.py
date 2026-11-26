"""Ego-only extension: read original 50Hz Road slope, no GT/reference access."""
import csv
from dataclasses import dataclass
from math import isfinite

from . import bank_m3_io as original
from vde.bias_removal import Signal


@dataclass(frozen=True)
class SimulationInput:
    sample: object
    road_slope: Signal


def read_inputs(path,identity,coordinate):
    held=None
    with path.open(newline='',encoding='utf-8-sig') as f:
        reader=csv.DictReader(f)
        for k,(s,row) in enumerate(zip(original.samples(path,identity,coordinate),reader)):
            t=float(row['t']);v=float(row['Road slope']) if row['Road slope'] else None
            if v is not None and not isfinite(v):v=None
            if k%2==0:held=(v,t)
            elif v!=held[0]:raise ValueError('Road slope changed outside declared50Hz source update')
            if t!=s.raw.t:raise ValueError('ego slope/frame time mismatch')
            yield SimulationInput(s,Signal(held[0],held[0] is not None,held[1]))
