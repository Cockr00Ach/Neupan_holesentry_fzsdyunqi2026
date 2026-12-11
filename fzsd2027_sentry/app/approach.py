"""Distance-based approach speed including command/actuator response latency."""
import math


def speed_limit(distance,maximum,acceleration,latency,settle_radius=.12):
    if not all(math.isfinite(v) for v in (distance,maximum,acceleration,latency,settle_radius)):
        return 0.
    if acceleration<=0 or maximum<=0 or latency<0:return 0.
    remaining=max(0.,distance-settle_radius)
    # v*t_latency + v²/(2*a) must fit before the settling radius.
    offset=acceleration*latency
    return min(maximum,max(0.,math.sqrt(offset*offset+2*acceleration*remaining)-offset))
