"""Turns raw mast-lidar returns into a single opponent position estimate.

No ground truth is ever read here - only (ranges, angle_min, angle_inc,
lidar_yaw) from the same Observation the brain itself receives, exactly
mirroring what a live /scan subscription gives the real robot. The mast
reflects a small cluster of hits (~7cm wide); we average them to one point
and track a simple decaying-confidence belief of where the opponent is
between sightings, since the lidar only reports a detection when the
opponent happens to be within range (world.py's detect_range, ~2.8m).
"""

import math


class OpponentEstimate:
    __slots__ = ('x', 'y', 'sigma', 'visible', 'seen_ever', 'vx', 'vy', 'age')

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.sigma = float('inf')   # position uncertainty (m), grows when unseen
        self.visible = False        # detected on the most recent scan
        self.seen_ever = False
        # Seconds since the last actual sighting. `visible` is False on every
        # tick without a fresh scan (strategy ticks at 20 Hz, the lidar at
        # 10 Hz), so anything reacting to the opponent must use `recent()`.
        self.age = float('inf')
        self.vx = 0.0                # smoothed world-frame velocity (m/s),
        self.vy = 0.0                # held (not decayed) between sightings -
        #                              only ever trust it alongside sigma.

    def recent(self, max_age):
        """Seen within the last `max_age` seconds (survives no-scan ticks)."""
        return self.seen_ever and self.age <= max_age

    def as_dict(self):
        return {'x': self.x, 'y': self.y, 'sigma': self.sigma,
                'visible': self.visible, 'seen_ever': self.seen_ever,
                'vx': self.vx, 'vy': self.vy, 'age': self.age}


class OpponentTracker:
    def __init__(self, sigma_growth=0.3, sigma_init=0.05, sigma_max=5.0, vel_smoothing=0.5):
        self.sigma_growth = sigma_growth   # m of added uncertainty per second unseen
        self.sigma_init = sigma_init
        self.sigma_max = sigma_max
        self.vel_smoothing = vel_smoothing  # 0..1, higher = trust the newest sample more
        self.opp = OpponentEstimate()
        self.last_points = []   # world-frame scan hits from the latest scan, for debug
        self._dt_since_sighting = 0.0

    def update(self, obs, dt):
        """Call every tick. `obs.ranges` is None on ticks without a fresh scan."""
        est = getattr(obs, 'opp_est', None)
        if est is not None:                    # opponent_node already did the tracking (ROS)
            return self.set_estimate(*est)
        self._dt_since_sighting += dt
        if self.opp.seen_ever:
            self.opp.age = self._dt_since_sighting
        beacon = getattr(obs, 'opp_xy', None)
        if beacon is not None:                 # external position of the opponent: always 'seen'
            return self._sighting(float(beacon[0]), float(beacon[1]))
        if obs.ranges is None:
            if self.opp.seen_ever:
                self.opp.sigma = min(self.sigma_max, self.opp.sigma + self.sigma_growth * dt)
            self.opp.visible = False
            return self.opp

        x0, y0, th = obs.pose
        pts = []
        for i, r in enumerate(obs.ranges):
            if not math.isfinite(r):
                continue
            world_angle = th + obs.lidar_yaw + obs.angle_min + i * obs.angle_inc
            pts.append((x0 + r * math.cos(world_angle), y0 + r * math.sin(world_angle)))
        self.last_points = pts

        if not pts:
            if self.opp.seen_ever:
                self.opp.sigma = min(self.sigma_max, self.opp.sigma + self.sigma_growth * dt)
            self.opp.visible = False
            return self.opp

        return self._sighting(sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))

    def set_estimate(self, x, y, vx, vy, sigma, age):
        """Take a finished estimate (opponent_node's /opponent/estimate)."""
        o = self.opp
        o.x, o.y, o.vx, o.vy = x, y, vx, vy
        o.sigma, o.age = sigma, age
        o.seen_ever = True
        o.visible = age < 0.15          # seen on (about) the latest scan
        self._dt_since_sighting = age
        return o

    def _sighting(self, cx, cy):
        # Velocity: finite difference against the last sighting (not the last
        # tick - the gap between two actual detections can span several
        # no-scan ticks), exponentially smoothed so one noisy mast-cluster
        # centroid doesn't swing the apparent heading wildly.
        if self.opp.seen_ever and self._dt_since_sighting > 1e-3:
            raw_vx = (cx - self.opp.x) / self._dt_since_sighting
            raw_vy = (cy - self.opp.y) / self._dt_since_sighting
            a = self.vel_smoothing
            self.opp.vx = a * raw_vx + (1 - a) * self.opp.vx
            self.opp.vy = a * raw_vy + (1 - a) * self.opp.vy
        self.opp.x, self.opp.y = cx, cy
        self.opp.sigma = self.sigma_init
        self.opp.visible = True
        self.opp.seen_ever = True
        self._dt_since_sighting = 0.0
        self.opp.age = 0.0
        return self.opp


class OppSpeedEstimator:
    """Learns how fast the opponent drives, during the match. Starts from a prior and only learns from
    clean samples (opponent visible, position fresh, clearly moving). Asymmetric EMA (time based): it
    climbs quickly towards faster samples (tau_up) and relaxes slowly towards slower ones (tau_down), so
    it follows the opponent's cruise speed, not its average over braking / turning. Clamped to [lo, hi]."""

    def __init__(self, prior=0.6, lo=0.3, hi=1.5, min_moving=0.1, tau_up=1.5, tau_down=6.0, max_sigma=0.3):
        self.lo, self.hi, self.min_moving = lo, hi, min_moving
        self.tau_up, self.tau_down, self.max_sigma = tau_up, tau_down, max_sigma
        self.speed = min(hi, max(lo, prior))
        self.n = 0

    def update(self, opp, dt):
        """opp: OpponentEstimate-like (x, y, vx, vy, sigma, visible, seen_ever); dt: seconds since last call."""
        if not (opp.seen_ever and opp.visible and opp.sigma <= self.max_sigma) or dt <= 0:
            return self.speed
        v = math.hypot(opp.vx, opp.vy)
        if v < self.min_moving:
            return self.speed
        v = min(self.hi, v)
        tau = self.tau_up if v > self.speed else self.tau_down
        self.speed += (1.0 - math.exp(-dt / tau)) * (v - self.speed)
        self.speed = min(self.hi, max(self.lo, self.speed))
        self.n += 1
        return self.speed
