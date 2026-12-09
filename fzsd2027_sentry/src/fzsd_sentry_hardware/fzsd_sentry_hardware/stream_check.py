"""Latch a source-time discontinuity independently of motion amplitude."""
import math

class StreamContinuity:
    def __init__(self,max_gap=.25):
        if not math.isfinite(max_gap) or max_gap<=0:raise ValueError('max_gap must be positive')
        self.max_gap=max_gap;self.last={};self.fault=None
    def observe(self,kind,stamp):
        if self.fault:return False
        if not math.isfinite(stamp) or stamp<=0:return False
        previous=self.last.get(kind)
        if previous is not None:
            if stamp-previous>self.max_gap:self.fault=kind+'_source_gap'
            elif stamp-previous<-.001:self.fault=kind+'_clock_regression'
        if self.fault:return False
        if previous is not None and stamp<=previous:return False
        self.last[kind]=stamp
        return True
