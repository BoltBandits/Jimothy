"""Fit an empirical wheel-RPM tuning range to labeled Red scoring trials."""

import numpy as np


def features(distance, roll):
    offset = (distance - 52.0) / 10.0
    roll_offset = roll / 30.0
    return np.array([1.0, offset, abs(roll_offset), roll_offset, offset * roll_offset])


def fit_envelope(trials):
    """Trials contain distance, roll, wheel RPM, makes, attempts, and a miss label."""
    equations = []
    for distance, roll, rpm, made, attempts, miss in trials:
        if made is None or miss == "right":
            continue
        pose = features(distance, roll)
        lower = np.r_[pose, -1.0]
        upper = np.r_[pose, 1.0]
        if made:
            weight = (made / attempts) ** 2
            equations.extend([(lower, rpm, 1, weight), (upper, rpm, -1, weight),
                              (np.r_[pose, 0.0], rpm, 0, weight * 0.55)])
        miss_weight = ((attempts - made) / attempts) ** 2
        if miss == "high":
            equations.append((upper, rpm - 20.0, 1, miss_weight))
        elif miss == "low":
            equations.append((lower, rpm + 20.0, -1, miss_weight))

    matrix = np.stack([row[0] for row in equations])
    targets = np.array([row[1] for row in equations])
    directions = np.array([row[2] for row in equations])
    weights = np.array([row[3] for row in equations])
    prior = np.array([2550.0, 0.0, 0.0, 0.0, 0.0, 55.0])
    regularization = np.array([0.02, 0.50, 0.75, 0.75, 1.2, 0.65])
    curvature_bound = np.linalg.norm(matrix.T @ (weights[:, None] * matrix)
                                     + np.diag(regularization), ord=2)
    coefficients = prior.copy()
    for _ in range(1500):
        residual = matrix @ coefficients - targets
        active = (directions == 0) | (directions * residual > 0)
        gradient = (matrix.T @ (weights * active * residual)
                    + regularization * (coefficients - prior))
        coefficients -= gradient / curvature_bound
        coefficients[-1] = np.clip(coefficients[-1], 25.0, 120.0)
    return coefficients


def predict_envelope(coefficients, distance, roll):
    midpoint = features(distance, roll) @ coefficients[:-1]
    return midpoint - coefficients[-1], midpoint + coefficients[-1]
