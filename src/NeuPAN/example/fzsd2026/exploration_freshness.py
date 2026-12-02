"""Source-time freshness and recoverable sensor waits for online exploration."""
from dataclasses import dataclass, field
import math


@dataclass
class ExplorationFreshness:
    map_timeout: float = 8.
    odom_timeout: float = 2.
    future_tolerance: float = .1
    bridge_timeout: float = 1.
    source: dict = field(default_factory=lambda: {'map': None, 'odom': None})
    last_clock: float | None = None
    waiting_reason: str | None = None
    epoch: int = 0

    def observe_clock(self, now):
        """Invalidate the previous simulation epoch and its recovery intent."""
        if not math.isfinite(now):
            raise ValueError('clock must be finite')
        rewound = self.last_clock is not None and now < self.last_clock - 1e-7
        self.last_clock = float(now)
        if rewound:
            self.epoch += 1
            self.source = {'map': None, 'odom': None}
            self.clear_wait()
        return rewound

    def accept(self, kind, stamp, now):
        """A delayed/duplicate callback cannot make an old source frame fresh."""
        timeout = self.map_timeout if kind == 'map' else self.odom_timeout
        if kind not in self.source:
            raise ValueError('unknown sensor stream')
        if not math.isfinite(stamp) or not math.isfinite(now):
            return False
        age = now - stamp
        previous = self.source[kind]
        if (age < -self.future_tolerance or age > timeout
                or (previous is not None and stamp <= previous)):
            return False
        self.source[kind] = float(stamp)
        return True

    def invalidate_map(self):
        self.source['map'] = None
        self.clear_wait()

    def reason(self, now):
        for kind, timeout, label in (
                ('odom', self.odom_timeout, 'odometry_stale'),
                ('map', self.map_timeout, 'occupancy_map_stale')):
            stamp = self.source[kind]
            if stamp is None or not -self.future_tolerance <= now - stamp <= timeout:
                return label
        return None

    def suspend(self, reason):
        if reason not in ('odometry_stale', 'occupancy_map_stale'):
            raise ValueError('only automatic sensor waits may recover')
        self.waiting_reason = reason

    def clear_wait(self):
        """Every explicit user control invalidates automatic recovery."""
        self.waiting_reason = None

    def can_resume(self, now, bridge, bridge_received_at):
        if self.waiting_reason is None or self.reason(now) is not None:
            return False
        if (bridge_received_at is None or not math.isfinite(bridge_received_at)
                or not 0. <= now - bridge_received_at <= self.bridge_timeout):
            return False
        try:
            speed = float(bridge.get('measured_speed', math.inf))
        except (TypeError, ValueError):
            return False
        # Require acknowledgment of the cancellation, rather than reviving a
        # previous goal or taking over a still-moving manual command.
        return (bridge.get('mode') == 'idle' and bridge.get('goal') is None
                and math.isfinite(speed) and 0. <= speed < .12)
