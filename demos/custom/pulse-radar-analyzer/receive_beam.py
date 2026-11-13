"""One receive look direction, using the radar UI's right-positive angles."""
import numpy as np


def receive_direction(mode, azimuth, elevation, tx_azimuth, tx_elevation,
                      offset=(0., 0., 0.), focus_m=20.):
    """Offset is TX minus RX: (right, up, forward), in parallel array axes.

    Focus distance is measured from TX along its selected ray. The resulting
    RX direction is fixed for every range/Doppler cell, not a per-cell search.
    """
    if mode not in ('manual', 'tx_parallel', 'tx_focus'):
        raise ValueError('Unknown receive steering mode')
    az, el = np.radians([azimuth, elevation] if mode == 'manual' else [tx_azimuth, tx_elevation])
    ray = np.array([np.sin(az)*np.cos(el), np.sin(el), np.cos(az)*np.cos(el)])
    if mode == 'tx_focus':
        if not np.isfinite(focus_m) or focus_m <= 0:
            raise ValueError('TX focus distance must be positive')
        ray = np.asarray(offset, float)+focus_m*ray
    if not np.isfinite(ray).all() or np.linalg.norm(ray) < 1e-9 or ray[2] < -1e-9:
        raise ValueError('Receive direction must lie in the forward hemisphere')
    ray /= np.linalg.norm(ray)
    return float(-ray[0]), float(ray[1])  # internal +u is screen-left


def fixed_beam_power(samples, frequency, spacing, direction):
    """Coherent planar receive beam for [velocity,row,column,delay]."""
    u,v = direction
    if not np.isfinite([u,v]).all() or u*u+v*v > 1+1e-9:
        raise ValueError('Invalid receive direction cosines')
    rows,cols=np.indices(samples.shape[1:3])
    weights=np.exp(-2j*np.pi*frequency*spacing/299792458.*(u*cols+v*rows))
    return abs(np.einsum('rc,vrcd->vd',weights,samples,optimize=False))**2
