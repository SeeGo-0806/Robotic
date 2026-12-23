"""Alicia-M v1.2 finger-local taxel coordinates in mm, in SDK channel order."""
import numpy as np

# The Studio Link7/Link8 footprint model, sampled at 10 columns with 6 points each.
# Each triple is (u, v_min, v_max). Do not mirror the right hand a second time.
# See docs/reviews/P2_02_03_SYNRIA_ACCEPTANCE.md for input hashes and scope.
_COLUMNS = {
    "left": (
        (3.4999985396959, -6.6454711854457855, 6.684867061674595),
        (9.388887855750333, -8.175006464123726, 8.212883353233337),
        (15.277777171804765, -9.662894859910011, 9.889488436281681),
        (21.166666487859196, -11.170363381505013, 11.124275952577591),
        (27.055555803913627, -12.719726517796516, 12.55484889447689),
        (32.94444511996806, -14.264928504824638, 14.241297125816345),
        (38.8333344360225, -15.795706167817116, 15.795706167817116),
        (44.72222375207693, -16.29395815730095, 16.29395815730095),
        (50.61111306813136, -14.848631203174591, 14.848631203174591),
        (56.50000238418579, -19.65718376636505, 19.65718376636505),
    ),
    "right": (
        (3.4999985396959, -6.684867061674595, 6.6454711854457855),
        (9.388887855750333, -8.212883353233337, 8.175006464123726),
        (15.277777171804765, -9.889488436281681, 9.662894859910011),
        (21.166666487859196, -11.124275952577591, 11.170363381505013),
        (27.055555803913627, -12.55484889447689, 12.719726517796516),
        (32.94444511996806, -14.241297125816345, 14.264928504824638),
        (38.8333344360225, -15.795706167817116, 15.795706167817116),
        (44.72222375207693, -16.29395815730095, 16.29395815730095),
        (50.61111306813136, -14.848631203174591, 14.848631203174591),
        (56.50000238418579, -19.65718376636505, 19.65718376636505),
    ),
}


def taxel_coordinates(side: str) -> np.ndarray:
    """A fresh (60, 2) array. This nominal mesh layout is not a physical calibration."""
    return expand_columns(_COLUMNS[side])


def expand_columns(columns) -> np.ndarray:
    """Shared channel order for Studio mesh projections and the packaged layout."""
    return np.asarray([(u, v) for u, lo, hi in columns
                       for v in np.linspace(lo, hi, 6)], dtype=np.float64)


def pressure_values(values) -> np.ndarray:
    """Check the raw frame before clamping negative noise. A complete zero frame is valid."""
    raw = np.asarray(values)
    if raw.shape != (60,) or raw.dtype.kind not in "iuf":
        raise ValueError("expected 60 numeric taxels")
    with np.errstate(over="ignore", invalid="ignore"):
        arr = raw.astype(np.float32)
    if not np.isfinite(arr).all():
        raise ValueError("nonfinite taxel")
    return np.maximum(arr, 0.0)
