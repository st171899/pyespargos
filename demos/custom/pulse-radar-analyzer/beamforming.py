"""Conventional narrowband planar-array beamforming.

ATWC SS25 Lecture 4, sections 4.1 and 4.4: evaluate the spatial DTFT at
psi_x = k dx cos(elevation) sin(azimuth), psi_y = k dy sin(elevation).
This is the continuous-direction counterpart of the spatial FFT. No visible
region mask or projection of rectangular FFT bins is needed.
"""

from functools import lru_cache

import numpy as np
from scipy import fft

SPEED_OF_LIGHT = 299792458.0
AZIMUTH_DEG = np.linspace(-90.0, 90.0, 361)
ELEVATION_DEG = np.linspace(-90.0, 90.0, 181)


def horizontal_power(samples, frequency_hz, spacing_m, bins=256):
    """Per-delay horizontal scan on the shader's uniform sin(angle) grid.

    Steer columns coherently, then combine row powers. This measures the
    horizontal direction cosine cos(elevation)*sin(azimuth); a true azimuth
    needs the elevation estimate from planar_power. Use the actual k*d,
    rather than assuming half-wavelength spacing as a bare FFT would.
    """
    columns = samples.shape[1]
    u = np.linspace(-1.0, 1.0, bins)
    phase = 2 * np.pi * frequency_hz * spacing_m / SPEED_OF_LIGHT
    weights = np.exp(-1j * phase * u[:, None] * np.arange(columns))
    # Tiny spatial dimension: avoid launching a BLAS thread team per map.
    beams = np.einsum("bc,rct->rbt", weights, samples, optimize=False)
    return np.sum(np.abs(beams) ** 2, axis=0)


def horizontal_mean_power(snapshots, frequency_hz, spacing_m, bins=256):
    """Average beam power from (pulse, row, column, delay) snapshots."""
    columns = snapshots.shape[2]
    conjugate = snapshots.conj()
    # Group cross products by column separation. Scan each direction only
    # once after averaging, independent of the number of snapshots.
    lag_power = np.stack([
        np.einsum("nrct,nrct->t", snapshots[:, :, lag:], conjugate[:, :, :columns-lag])
        for lag in range(columns)
    ]) / len(snapshots)
    phase = 2 * np.pi * frequency_hz * spacing_m / SPEED_OF_LIGHT
    u = np.linspace(-1.0, 1.0, bins)
    steering = np.exp(-1j * phase * u[:, None] * np.arange(1, columns))
    power = lag_power[0].real + 2 * np.einsum("bc,ct->bt", steering, lag_power[1:]).real
    return np.maximum(power, 0)


def pulse_spectrum(profiles, present, slots, suppress):
    """Weighted coherent spectra of range profiles on one observed PRI lattice.

    profiles has axes pulse, antenna, delay. A missing pulse keeps its PRI
    slot, and each antenna uses only its own acquired weight.
    """
    size = int(slots[-1]) + 1
    taper = np.hanning(size + 2)[1:-1][slots].astype(np.float32)
    weight = taper[:, None] * present
    total = weight.sum(axis=0)
    if suppress:
        summed = np.einsum("pa,pad->ad", weight, profiles)
        mean = np.divide(summed, total[:, None], out=np.zeros_like(summed), where=total[:, None] > 0)
        profiles = profiles - mean
    weights = np.divide(weight, total, out=np.zeros_like(weight), where=total > 0)
    lattice = np.zeros((*profiles.shape[1:], fft.next_fast_len(2 * size)), np.complex64)
    lattice[..., slots] = (profiles * weights[..., None]).transpose(1, 2, 0)
    spectra = fft.fft(lattice, axis=-1, overwrite_x=True).transpose(2, 0, 1)
    if suppress:
        spectra[0] = 0
    return spectra


def range_angle_power(spectra, frequency_hz, spacing_m, bins=256):
    """Project Doppler-resolved antenna voltages onto range and azimuth.

    The input axes are Doppler, row, column, delay. As in the MIMO radar,
    sum spatial cross products by lag within each row, then take the
    strongest Doppler power at each range and direction. Keep the full
    beam power in the map and use directional excess to select a bearing.
    """
    dopplers, _, columns, delays = spectra.shape
    fft_size = fft.next_fast_len(max(bins, 2 * columns))
    directions = np.linspace(-1, 1, bins)
    periodic_index = directions * (frequency_hz * spacing_m / SPEED_OF_LIGHT) * fft_size
    edge = min(fft_size // 2, int(periodic_index[-1]))
    left = np.floor(periodic_index).astype(int)
    fraction = (periodic_index - left).astype(np.float32)
    right = (left + 1) % fft_size
    left %= fft_size
    power = np.empty((bins, delays), np.float32)
    best_score = 0.0
    strongest = None
    for start in range(0, delays, 8):
        block = spectra[..., start:start + 8]
        conjugate = block.conj()
        lags = np.empty((dopplers, block.shape[-1], columns), np.complex64)
        for lag in range(columns):
            lags[..., lag] = np.einsum("frct,frct->ft", block[:, :, lag:], conjugate[:, :, :columns-lag])
        beams = fft.hfft(lags, n=fft_size, axis=-1)
        # Project on the FFT grid first. Only the projected map needs
        # interpolation to the display's uniform direction-cosine bins.
        projected = beams.max(axis=0)
        visible = projected[:, left] * (1 - fraction) + projected[:, right] * fraction
        mapped = power[:, start:start + block.shape[-1]]
        np.maximum(visible.T, 0, out=mapped)
        # Compare each candidate with the typical Doppler power at its
        # range. Direct-path fluctuations can raise that floor sharply.
        local_peak = beams[..., :edge + 1].max(axis=-1)
        if edge:
            np.maximum(local_peak, beams[..., -edge:].max(axis=-1), out=local_peak)
        pedestal = lags[..., 0].real
        local_peak -= pedestal
        local_peak[local_peak <= 0.5 * pedestal] = 0
        noise = np.median(pedestal, axis=0)
        score = local_peak / np.maximum(noise, 1e-12)
        doppler, delay = np.unravel_index(score.argmax(), score.shape)
        if score[doppler, delay] > best_score:
            best_score = float(score[doppler, delay])
            strongest = (int(doppler), int(start + delay), float(local_peak[doppler, delay]))
    return power, strongest


@lru_cache(maxsize=2)
def _steering(rows, columns, frequency_hz, spacing_m):
    azimuth = np.deg2rad(AZIMUTH_DEG)[None, :]
    elevation = np.deg2rad(ELEVATION_DEG)[:, None]
    k_d = 2 * np.pi * frequency_hz * spacing_m / SPEED_OF_LIGHT
    psi_x = k_d * np.cos(elevation) * np.sin(azimuth)
    psi_y = k_d * np.sin(elevation) * np.ones_like(azimuth)
    row, column = np.indices((rows, columns))
    phase = psi_x[..., None] * column.ravel() + psi_y[..., None] * row.ravel()
    return np.exp(-1j * phase).reshape(-1, rows * columns)


def planar_power(samples, frequency_hz, spacing_m):
    """Return elevation-by-azimuth power of uniformly weighted delay-and-sum beams.

    Input shape is (rows, columns, snapshots), with positive spatial phase
    progression corresponding to positive direction cosines. Antenna signals
    are summed coherently, then power is averaged over snapshots. The sample
    covariance gives exactly that result without forming every beam's time trace.
    """
    samples = np.asarray(samples)
    if samples.ndim != 3 or min(samples.shape) < 1:
        raise ValueError("samples must have nonempty rows, columns and snapshots")
    if not np.isfinite(frequency_hz) or frequency_hz <= 0 or not np.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError("frequency and antenna spacing must be positive and finite")
    rows, columns, snapshots = samples.shape
    signals = samples.reshape(rows * columns, snapshots)
    covariance = signals @ signals.conj().T / snapshots
    weights = _steering(rows, columns, float(frequency_hz), float(spacing_m))
    power = np.einsum("bi,ij,bj->b", weights, covariance, weights.conj(), optimize=True).real
    return np.maximum(power, 0).reshape(len(ELEVATION_DEG), len(AZIMUTH_DEG)) / (rows * columns) ** 2
