import numpy as np
from t4_scan import ScanOdometry, LIDAR_OFFSET


def planar_points(ranges, angle_min, increment, range_min, range_max, attitude):
    r = np.asarray(ranges, dtype=float)
    mask = np.isfinite(r) & (r >= max(range_min, .12)) & (r < min(range_max - .02, 19.))
    idx = np.flatnonzero(mask)
    a = angle_min + idx * increment
    p = np.column_stack((r[idx] * np.cos(a), r[idx] * np.sin(a), np.zeros(len(idx)))) + LIDAR_OFFSET
    world = p @ attitude.T
    valid = ~((np.abs(p[:, 0]) < .46) & (np.abs(p[:, 1]) < .27)) & (world[:, 2] > -.16)
    return world[valid, :2], idx[valid]


class CourseOdometry(ScanOdometry):
    def __init__(self):
        super().__init__()
        self.velocity = np.zeros(2)
        self.last_time = None
        self.last_good = None
        self.accepted = 0
        self.rejected = 0

    def update_scan(self, points, indices, yaw, stamp, body_velocity=None):
        if self.last_time is not None and stamp <= self.last_time:
            return False
        dt = 0. if self.last_time is None else min(stamp - self.last_time, .25)
        self.last_time = stamp
        if self.reference is None:
            ok = self.set_reference(points, indices, yaw)
            if ok:
                self.last_good = stamp
            return ok
        if body_velocity is None:
            prior_v = self.velocity if self.last_good is not None and stamp - self.last_good < .4 else np.zeros(2)
        else:
            c, s = np.cos(yaw), np.sin(yaw)
            prior_v = .85 * np.array([[c, -s], [s, c]]) @ np.asarray(body_velocity)
        speed = np.linalg.norm(prior_v)
        if speed > .4:
            prior_v *= .4 / speed
        prior = self.position + prior_v * dt
        estimate = prior.copy()
        ok = len(points) >= 35
        for _ in range(7):
            if not ok:
                break
            dist, nearest = self.reference.query(points + estimate)
            matched = dist < .25
            if matched.sum() < max(30, len(points)//4):
                ok = False
                break
            n = self.normals[nearest[matched]]
            delta = self.reference.data[nearest[matched]] - points[matched] - estimate
            residual = np.sum(n * delta, axis=1)
            w = np.sqrt(np.minimum(1., .035 / np.maximum(np.abs(residual), 1e-8)))
            A = np.vstack((n * w[:, None], np.eye(2) * 2.))
            b = np.r_[residual * w, 2. * (prior - estimate)]
            step = np.linalg.lstsq(A, b, rcond=None)[0]
            estimate += step
            if np.linalg.norm(step) < .0005:
                break
        if ok:
            dist, nearest = self.reference.query(points + estimate)
            matched = dist < .2
            if matched.sum() < max(30, len(points)//4):
                ok = False
            else:
                e = self.reference.data[nearest[matched]] - points[matched] - estimate
                error = np.sum(e * self.normals[nearest[matched]], axis=1)
                ok = np.median(np.abs(error)) < .045 and np.linalg.norm(estimate - self.position) <= max(.09, .6*dt)
        if not ok:
            self.rejected += 1
            self.velocity *= .5
            return False
        if dt > .001:
            self.velocity = .6 * self.velocity + .4 * (estimate - self.position) / dt
        self.position = estimate
        self.accepted += 1
        self.last_good = stamp
        turn = np.arctan2(np.sin(yaw - self.reference_yaw), np.cos(yaw - self.reference_yaw))
        if np.linalg.norm(estimate - self.reference_position) > .35 or abs(turn) > .3:
            self.set_reference(points, indices, yaw)
        return True
