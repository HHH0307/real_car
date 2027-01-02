"""Shared car_1 geometry. Offline sweeps use separate, isolated copies."""
from pathlib import Path
import math
import yaml


def load_geometry():
    root = Path(__file__).resolve().parents[1]
    g = yaml.safe_load((root/'config/vehicles/car_1.yaml').read_text())['geometry']
    if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in g.values()):
        raise ValueError('Invalid car_1 geometry')
    if not (g['imu_ahead'] < g['wheelbase'] and
            g['rear_min'] <= g['rear_max'] < g['length'] - g['wheelbase'] and
            max(g['front_track'], g['rear_track']) <= g['width'] and
            g['max_curvature'] <= .90 and g['horizon'] <= 2.):
        raise ValueError('Inconsistent car_1 geometry')
    g['front'] = g['length'] - g['rear_min'] - g['imu_ahead'] + g['padding']
    g['rear'] = g['imu_ahead'] + g['rear_max'] + g['padding']
    g['half_width'] = g['width']/2 + g['padding']
    return g
