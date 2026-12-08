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
    lag_power = np.stack([np.einsum("nrct,nrct->t", snapshots[:, :, lag:], conjugate[:, :, : columns - lag]) for lag in range(columns)]) / len(snapshots)
    phase = 2 * np.pi * frequency_hz * spacing_m / SPEED_OF_LIGHT
    u = np.linspace(-1.0, 1.0, bins)
    steering = np.exp(-1j * phase * u[:, None] * np.arange(1, columns))
    power = lag_power[0].real + 2 * np.einsum("bc,ct->bt", steering, lag_power[1:]).real
    return np.maximum(power, 0)


def _pulse_spectrum(profiles, weights, slots, fft_size, suppress):
    """Transform one range tile, leaving missing PRI slots at zero."""
    if suppress:
        profiles = profiles - np.einsum("pa,pad->ad", weights, profiles)
    lattice = np.zeros((*profiles.shape[1:], fft_size), np.complex64)
    lattice[..., slots] = (profiles * weights[..., None]).transpose(1, 2, 0)
    spectra = fft.fft(lattice, axis=-1, overwrite_x=True).transpose(2, 0, 1)
    if suppress:
        spectra[0] = 0
    return spectra


def range_angle_power(profiles, present, slots, suppress, geometry, frequency_hz, spacing_m, bins=256):
    """Beamform each slow-time Doppler bin and project the strongest power.

    Range-profile axes are pulse, antenna and delay. Delays are tiled so the
    Doppler and spatial transforms can share scratch data without retaining the
    whole Doppler × antenna × delay cube. Return the best bearing's complex
    aperture samples for the planar angle estimator.
    """
    delays = profiles.shape[-1]
    columns = geometry.shape[-1]
    valid = (geometry >= 0) & (geometry < profiles.shape[1])
    antenna_indices = geometry[valid]
    pulse_count = int(slots[-1]) + 1
    doppler_size = fft.next_fast_len(2 * pulse_count)
    taper = np.hanning(pulse_count + 2)[1:-1][slots].astype(np.float32)
    weight = taper[:, None] * present
    total = weight.sum(axis=0)
    weights = np.divide(weight, total, out=np.zeros_like(weight), where=total > 0)
    fft_size = fft.next_fast_len(max(bins, 2 * columns))
    correlation_size = fft.next_fast_len(2 * columns - 1, real=True)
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
        spectra = _pulse_spectrum(profiles[..., start : start + 8], weights, slots, doppler_size, suppress)
        dopplers, _, width = spectra.shape
        aperture = np.zeros((dopplers, width, *geometry.shape), np.complex64)
        aperture[..., valid] = spectra[:, antenna_indices, :].transpose(0, 2, 1)

        # Wiener–Khinchin gives the sum of row cross-products at every
        # antenna separation. Pad to get linear, rather than cyclic, lags.
        voltage = fft.fft(aperture, n=correlation_size, axis=-1)
        row_power = np.einsum("ftrc,ftrc->ftc", voltage.real, voltage.real)
        row_power += np.einsum("ftrc,ftrc->ftc", voltage.imag, voltage.imag)
        lags = fft.ihfft(row_power, axis=-1)[..., :columns]
        beams = fft.hfft(lags, n=fft_size, axis=-1)
        # Interpolate after projecting, so the display is uniform in
        # direction cosine for the actual antenna spacing and RF frequency.
        projected = beams.max(axis=0)
        visible = projected[:, left] * (1 - fraction) + projected[:, right] * fraction
        np.maximum(visible.T, 0, out=power[:, start : start + width])

        # Compare each candidate with the typical Doppler power at its range.
        local_peak = beams[..., : edge + 1].max(axis=-1)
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
            strongest = (aperture[doppler, delay, ..., None].copy(), float(local_peak[doppler, delay]))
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
