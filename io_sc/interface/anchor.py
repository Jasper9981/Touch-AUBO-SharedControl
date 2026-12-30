"""Planar clutch mapping. Input offset in mm from the latest engagement."""
import numpy as np

STEP_M = 0.012
ANCHOR_GAIN = 4.5
ANCHOR_RADIUS = .500  # metres, simulation only
HAND_EPS_MM = .15


class Anchor:
    """Independent human reference for one engaged segment, in workspace metres."""
    def __init__(self, xy):
        self.origin = xy.copy()
        self.reference = self.origin.copy()
        self.saturated = False
        self.clipped = False

    def step(self, offset_mm):
        # Mapper already subtracts the raw X, -Z position at button-down.
        arm = offset_mm * (ANCHOR_GAIN / 1000.)
        radius = float(np.linalg.norm(arm))
        self.saturated = radius >= ANCHOR_RADIUS
        if self.saturated:
            arm *= ANCHOR_RADIUS / radius
        ref = self.origin + arm
        delta = ref - self.reference
        length = float(np.linalg.norm(delta))
        self.clipped = length > STEP_M + 1.e-12
        if length <= HAND_EPS_MM * ANCHOR_GAIN / 1000.:
            # Retain the last reference, so slow deliberate steps accumulate.
            return np.zeros(2)
        # Consume the entire change even if limited. Do not catch up on a hold
        # or infer the operator's next direction from the assisted end point.
        self.reference = ref
        return delta / max(STEP_M, length)


def norm(x):
    return float(np.linalg.norm(x))

def limit(raw, h):
    """Direction belongs to the controller. Hand speed sets the shared ceiling."""
    raw = np.asarray(raw, dtype=float)
    if raw.shape != (2,) or not np.isfinite(raw).all():
        raise ValueError('invalid_controller_command')
    return raw * min(1., min(1., norm(h))/max(1.e-12,norm(raw)))
