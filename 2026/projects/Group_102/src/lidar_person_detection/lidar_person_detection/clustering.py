import math


class LidarClustering:
    """Split an ordered LaserScan into contiguous groups of nearby points."""

    def __init__(self, distance_threshold=0.15, min_points=3):
        self.distance_threshold = distance_threshold
        self.min_points = min_points

    @staticmethod
    def _distance(a, b):
        return math.hypot(b[0] - a[0], b[1] - a[1])

    def find_clusters(self, points):
        clusters = []
        current = []

        for point in points:
            # None marks an invalid beam. Do not join points across a gap.
            if point is None:
                if len(current) >= self.min_points:
                    clusters.append(current)
                current = []
                continue

            if not current:
                current = [point]
                continue

            if self._distance(current[-1], point) <= self.distance_threshold:
                current.append(point)
            else:
                if len(current) >= self.min_points:
                    clusters.append(current)
                current = [point]

        if len(current) >= self.min_points:
            clusters.append(current)

        return clusters
