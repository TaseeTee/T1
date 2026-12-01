import numpy as np


def clean_ranges(ranges, angle_min, increment, range_min, range_max,
                 trunk_translation, trunk_rotation, map_translation, map_rotation):
    r = np.asarray(ranges, dtype=float).copy()
    r[(r < range_min) | np.isneginf(r)] = np.nan
    indices = np.flatnonzero(np.isfinite(r) & (r < range_max - 0.02))
    angles = angle_min + indices * increment
    rays = np.vstack((r[indices] * np.cos(angles), r[indices] * np.sin(angles),
                      np.zeros(len(indices))))
    body = trunk_rotation @ rays + np.asarray(trunk_translation)[:, None]
    world = map_rotation @ rays + np.asarray(map_translation)[:, None]
    self_hit = ((np.abs(body[0]) < 0.30) & (np.abs(body[1]) < 0.13)
                & (np.abs(body[2]) < 0.14))
    ground = world[2] < -0.20
    r[indices[self_hit | ground]] = np.nan
    r[np.isfinite(r) & (r >= range_max - 0.02)] = np.inf
    return r


class EvidenceGrid:
    def __init__(self, size=1200, resolution=0.05):
        self.size = size
        self.resolution = resolution
        self.origin = -size * resolution / 2
        self.votes = np.zeros((size, size), dtype=np.int8)
        self.seen = np.zeros((size, size), dtype=bool)

    def reset(self):
        self.votes.fill(0)
        self.seen.fill(False)

    def cells(self, points):
        ij = np.floor((points - self.origin) / self.resolution).astype(int)
        inside = np.all((ij >= 0) & (ij < self.size), axis=0)
        return np.unique(ij[1, inside] * self.size + ij[0, inside])

    def integrate(self, ranges, angle_min, increment, limit, translation, rotation):
        r = np.asarray(ranges)
        valid = ~np.isnan(r) & (r > 0)
        if not np.any(valid):
            return False
        angles = angle_min + np.flatnonzero(valid) * increment
        r = r[valid]
        hits = r < limit
        distance = np.minimum(r, limit)
        directions = rotation[:2, :2] @ np.array([np.cos(angles), np.sin(angles)])
        start = np.asarray(translation)[:2]
        steps = np.arange(0, distance.max(), self.resolution * 0.7)
        beam, step = np.nonzero(steps[None, :] < distance[:, None] - self.resolution)
        free = self.cells(start[:, None] + directions[:, beam] * steps[step])
        occupied = self.cells(start[:, None] + directions[:, hits] * distance[hits])
        free = np.setdiff1d(free, occupied, assume_unique=True)
        votes = self.votes.ravel()
        seen = self.seen.ravel()
        votes[free] = np.maximum(-4, votes[free] - 2)
        votes[occupied] = np.minimum(8, np.maximum(0, votes[occupied]) + 3)
        seen[free] = True
        seen[occupied] = True
        return True

    def occupancy(self):
        data = np.full(self.votes.shape, 45, dtype=np.int8)
        data[self.seen & (self.votes <= 0)] = 0
        data[self.votes >= 5] = 100
        data[(self.votes > 0) & (self.votes < 5)] = 65
        return data
