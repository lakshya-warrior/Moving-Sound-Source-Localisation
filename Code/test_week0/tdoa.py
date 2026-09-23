"""
tdoa.py
GCC-PHAT: the standard robust algorithm for estimating the Time Difference
Of Arrival (TDOA) between two microphone recordings of the same sound.
Far more robust to noise/reverb than plain cross-correlation because it
whitens the spectrum before correlating (PHAT = phase transform).
"""
import numpy as np


def gcc_phat(sig: np.ndarray, ref: np.ndarray, fs: int,
             max_tau: float | None = None, interp: int = 16):
    """
    Estimate the delay of `sig` relative to `ref`.

    Positive tau  -> sig arrived AFTER ref (ref's mic heard it first)
    Negative tau  -> sig arrived BEFORE ref (sig's mic heard it first)

    max_tau: if you know the physical max possible delay (baseline / speed
             of sound), pass it here to restrict the search and reject
             spurious correlation peaks from noise/echoes.
    interp:  upsampling factor for sub-sample delay resolution.
    """
    n = sig.shape[0] + ref.shape[0]
    SIG = np.fft.rfft(sig, n=n)
    REF = np.fft.rfft(ref, n=n)
    R = SIG * np.conj(REF)
    R /= (np.abs(R) + 1e-15)  # phase transform: keep phase, drop magnitude

    cc = np.fft.irfft(R, n=interp * n)
    max_shift = int(interp * n / 2)
    if max_tau is not None:
        max_shift = min(int(interp * fs * max_tau), max_shift)

    cc = np.concatenate((cc[-max_shift:], cc[:max_shift + 1]))
    shift = np.argmax(np.abs(cc)) - max_shift
    tau = shift / float(interp * fs)
    return tau, cc


def locate_source_2d(mic_positions, tdoas, ref_index: int = 0,
                      speed_of_sound: float = 343.0, initial_guess=None):
    """
    Solve for a 2D source position given >=3 mics with known (x, y) positions
    (meters) and the TDOA of each mic relative to a reference mic.

    mic_positions: list of (x, y) tuples, e.g. [(0,0), (2,0), (0,2)]
    tdoas: list of the same length; tdoas[i] = (arrival time at mic i) -
           (arrival time at mic[ref_index]), in seconds. Entry at ref_index
           is ignored.
    Returns (x, y) estimate and the scipy least_squares result object
    (result.cost near 0 means a good/consistent fit; large cost means the
    measurements were inconsistent -- e.g. a bad TDOA reading).

    Needs at least 3 non-collinear mics for a unique 2D fix. Collinear or
    near-collinear placement makes the system ill-conditioned (you'll see
    a huge or unstable answer).
    """
    from scipy.optimize import least_squares

    mics = np.array(mic_positions, dtype=float)
    ref = mics[ref_index]

    def residuals(p):
        src = np.array(p)
        d_ref = np.linalg.norm(src - ref)
        res = []
        for i, mic in enumerate(mics):
            if i == ref_index:
                continue
            d_i = np.linalg.norm(src - mic)
            expected_diff = d_i - d_ref
            measured_diff = speed_of_sound * tdoas[i]
            res.append(expected_diff - measured_diff)
        return res

    if initial_guess is None:
        initial_guess = mics.mean(axis=0)

    result = least_squares(residuals, initial_guess)
    return result.x, result
    """
    Far-field (plane-wave) approximation: converts a TDOA into an angle
    (in degrees) measured from the line joining mic1 -> mic2.

    0 deg   = source is off to the mic2 side, in line with the baseline
    90 deg  = source is broadside (equidistant from both mics)
    180 deg = source is off to the mic1 side

    NOTE: with only 2 mics there's a front/back mirror ambiguity -- this
    angle describes a cone around the baseline axis, not a single ray.
    You cannot tell "above" the baseline from "below" it.
    """
    path_diff = tau * speed_of_sound          # extra distance traveled to mic2 vs mic1
    path_diff = max(-baseline_m, min(baseline_m, path_diff))  # clamp for acos domain
    angle_rad = np.arccos(path_diff / baseline_m)
    return float(np.degrees(angle_rad))
