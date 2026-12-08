"""Fixed-size point store split by lateral acceleration, so long straight driving cannot swamp the fit."""

import numpy as np


class Buckets:
    """One ring buffer per lateral-acceleration bucket. Fixed arrays, so it ports to C."""

    def __init__(self, bounds: list[float], max_points: int):
        """Creates empty buckets.

        Args:
            bounds: Increasing a_lat edges; bucket ``i`` holds ``bounds[i] ≤ a < bounds[i+1]``.
            max_points: Size of each ring buffer.
        """
        self.bounds = np.asarray(bounds, dtype=float)
        nb = len(bounds) - 1
        self.a = np.zeros((nb, max_points))
        self.u = np.zeros((nb, max_points))
        self.count = np.zeros(nb, dtype=int)
        self.head = np.zeros(nb, dtype=int)

    @property
    def n_buckets(self) -> int:
        """Number of buckets."""
        return len(self.count)

    def index(self, a_lat: float) -> int:
        """Bucket of ``a_lat``, or -1 when outside the outer edges."""
        if a_lat < self.bounds[0] or a_lat >= self.bounds[-1]:
            return -1
        return int(np.searchsorted(self.bounds, a_lat, side="right") - 1)

    def add(self, a_lat: float, u: float) -> int:
        """Stores one point, replacing the oldest when the bucket is full.

        Returns:
            The bucket used, or -1 when the point was outside the edges and dropped.
        """
        b = self.index(a_lat)
        if b < 0:
            return -1
        cap = self.a.shape[1]
        h = self.head[b]
        self.a[b, h], self.u[b, h] = a_lat, u
        self.head[b] = (h + 1) % cap
        self.count[b] = min(self.count[b] + 1, cap)
        return b

    def ready(self, min_per_bucket: int, min_total: int) -> bool:
        """True when every bucket and the total have enough points to fit."""
        return bool(self.count.min() >= min_per_bucket and self.count.sum() >= min_total)

    def points(self) -> tuple[np.ndarray, np.ndarray]:
        """All stored points, ``(a_lat, u)``."""
        a = np.concatenate([self.a[b, : self.count[b]] for b in range(self.n_buckets)])
        u = np.concatenate([self.u[b, : self.count[b]] for b in range(self.n_buckets)])
        return a, u
