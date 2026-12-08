import math


class HumanClassifier:
    """
    Geometric leg-pair heuristic.

    This is not a trained human detector: pairs of compact clusters with
    human-like spacing are treated as possible people.
    """

    def __init__(self):
        self.min_leg_width = 0.025
        self.max_leg_width = 0.28
        self.min_points = 3
        self.max_points = 35
        self.min_leg_spacing = 0.12
        self.max_leg_spacing = 0.65
        self.max_depth_difference = 0.45
        self.max_abs_bearing = math.radians(55.0)

    @staticmethod
    def extract_features(cluster):
        xs = [p[0] for p in cluster]
        ys = [p[1] for p in cluster]
        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)

        # Maximum pairwise diameter gives a compact-cluster measure.
        diameter = 0.0
        for i in range(len(cluster)):
            for j in range(i + 1, len(cluster)):
                diameter = max(
                    diameter,
                    math.hypot(cluster[i][0] - cluster[j][0],
                               cluster[i][1] - cluster[j][1])
                )

        return {
            "x": cx,
            "y": cy,
            "width": diameter,
            "points": len(cluster),
            "range": math.hypot(cx, cy),
        }

    def find_leg_candidates(self, clusters):
        legs = []
        for cluster in clusters:
            if not self.min_points <= len(cluster) <= self.max_points:
                continue

            f = self.extract_features(cluster)
            if not self.min_leg_width <= f["width"] <= self.max_leg_width:
                continue

            # LaserScan angle zero is forward (+X in the robot frame).
            if f["x"] <= 0.10:
                continue
            if abs(math.atan2(f["y"], f["x"])) > self.max_abs_bearing:
                continue

            legs.append(f)
        return legs

    def find_people(self, legs):
        people = []
        for i in range(len(legs)):
            for j in range(i + 1, len(legs)):
                a, b = legs[i], legs[j]
                spacing = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                depth_difference = abs(a["range"] - b["range"])

                if not self.min_leg_spacing <= spacing <= self.max_leg_spacing:
                    continue
                if depth_difference > self.max_depth_difference:
                    continue

                x = (a["x"] + b["x"]) / 2.0
                y = (a["y"] + b["y"]) / 2.0
                distance = math.hypot(x, y)
                bearing = math.atan2(y, x)

                people.append({
                    "x": x,
                    "y": y,
                    "distance": distance,
                    "bearing": bearing,
                    "leg_spacing": spacing,
                })

        # Prefer the nearest valid candidate in front of the robot.
        people.sort(key=lambda p: p["distance"])
        return people
