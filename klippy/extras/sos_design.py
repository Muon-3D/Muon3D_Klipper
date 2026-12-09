# Second order section (SOS) filter design without SciPy
#
# Copyright (C) 2026  Muon3D
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# MUON: trigger_analog.DigitalFilter used five scipy.signal functions, all
# at config load: butter, iirnotch, tf2sos, sosfilt_zi and sosfiltfilt.
# SciPy is about 136 MB in the printer's venv, and importing scipy.signal
# took 3-4 s of klippy's start on a CM4. These are the same calculations,
# ported so that their output matches SciPy's: the same sections, in the
# same order, with the gain in the same place. The MCU receives the
# coefficients as 32-bit fixed point, and those come out identical;
# test/sos_design/test_sos_design.py checks it against SciPy.
import cmath, math

######################################################################
# Butterworth design (scipy.signal.butter, output='sos')
######################################################################

def butter(order, freq, btype, fs):
    if order < 1 or order != int(order):
        raise ValueError("filter order must be a positive integer, not %s"
                         % (order,))
    if not 0. < freq < fs / 2.:
        raise ValueError("filter frequency %s must be between 0 and half"
                         " the sample rate (%s)" % (freq, fs / 2.))
    order = int(order)
    # Analog Butterworth prototype poles (scipy buttap)
    proto = [-cmath.exp(1j * math.pi * m / (2 * order))
             for m in range(-order + 1, order, 2)]
    # Pre-warp the cutoff for the bilinear transform
    warped = 2. * fs * math.tan(math.pi * freq / fs)
    if btype == "lowpass":
        zeros = []
        poles = [warped * p for p in proto]
        gain = warped ** order
    elif btype == "highpass":
        zeros = [0j] * order
        poles = [warped / p for p in proto]
        prod = 1. + 0j
        for p in proto:
            prod *= -p
        gain = (1. / prod).real
    else:
        raise ValueError("unknown filter type '%s'" % (btype,))
    zeros, poles, gain = _bilinear_zpk(zeros, poles, gain, fs)
    return _zpk2sos(zeros, poles, gain)

def _bilinear_zpk(zeros, poles, gain, fs):
    fs2 = 2. * fs
    zd = [(fs2 + z) / (fs2 - z) for z in zeros]
    pd = [(fs2 + p) / (fs2 - p) for p in poles]
    # Zeros at infinity move to the Nyquist frequency
    zd += [-1. + 0j] * (len(poles) - len(zeros))
    num = 1. + 0j
    for z in zeros:
        num *= fs2 - z
    den = 1. + 0j
    for p in poles:
        den *= fs2 - p
    return zd, pd, gain * (num / den).real

######################################################################
# Zeros and poles to sections (scipy.signal.zpk2sos, pairing='nearest')
######################################################################

def _isreal(c):
    return c.imag == 0.

def _cplxreal(vals):
    # scipy's _cplxreal: the complex values with a positive imaginary part
    # (sorted by real part), then the real values (sorted), all complex
    tol = 100. * 2.220446049250313e-16
    cpx, real = [], []
    for v in vals:
        if abs(v.imag) <= tol * abs(v):
            real.append(v.real)
        elif v.imag > 0.:
            cpx.append(v)
    cpx.sort(key=lambda c: (c.real, abs(c.imag)))
    real.sort()
    return cpx + [complex(r) for r in real]

def _nearest_idx(fro, to, which):
    for i in sorted(range(len(fro)), key=lambda i: abs(fro[i] - to)):
        if which == "any" or (which == "real") == _isreal(fro[i]):
            return i
    raise ValueError("no %s zero to pair with a pole" % (which,))

def _poly(roots):
    c = [1. + 0j]
    for r in roots:
        c = ([c[0]] + [c[i] - r * c[i - 1] for i in range(1, len(c))]
             + [-r * c[-1]])
    return [v.real for v in c] + [0.] * (3 - len(c))

def _section(zeros, poles):
    return _poly(zeros) + _poly(poles)

def _zpk2sos(zeros, poles, gain):
    zeros = [complex(z) for z in zeros]
    poles = [complex(p) for p in poles]
    # An odd order gets a pole and a zero at the origin, so that every
    # section is second order
    if len(poles) % 2 == 1:
        poles.append(0j)
        zeros.append(0j)
    n_sections = len(poles) // 2
    zeros = _cplxreal(zeros)
    poles = _cplxreal(poles)
    sos = []
    for _ in range(n_sections):
        # The pole nearest the unit circle first, paired with its nearest
        # zeros; the list is reversed below, so it ends up last
        i = min(range(len(poles)), key=lambda j: abs(1. - abs(poles[j])))
        p1 = poles.pop(i)
        if _isreal(p1) and not any(_isreal(p) for p in poles):
            # The last real pole
            z1 = zeros.pop(_nearest_idx(zeros, p1, "real"))
            sos.append(_section([z1], [p1]))
            continue
        if (len(poles) + 1 == len(zeros) and not _isreal(p1)
                and sum(_isreal(p) for p in poles) == 1
                and sum(_isreal(z) for z in zeros) == 1):
            # One real pole and one real zero left: pair with complex zeros
            z1 = zeros.pop(_nearest_idx(zeros, p1, "complex"))
            sos.append(_section([z1, z1.conjugate()],
                                [p1, p1.conjugate()]))
            continue
        if _isreal(p1):
            reals = [j for j in range(len(poles)) if _isreal(poles[j])]
            p2 = poles.pop(min(reals, key=lambda j: abs(abs(poles[j]) - 1.)))
        else:
            p2 = p1.conjugate()
        if not zeros:
            sos.append(_section([], [p1, p2]))
            continue
        z1 = zeros.pop(_nearest_idx(zeros, p1, "any"))
        if not _isreal(z1):
            sos.append(_section([z1, z1.conjugate()], [p1, p2]))
        elif zeros:
            z2 = zeros.pop(_nearest_idx(zeros, p1, "real"))
            sos.append(_section([z1, z2], [p1, p2]))
        else:
            sos.append(_section([z1], [p1, p2]))
    sos.reverse()
    sos[0] = [c * gain for c in sos[0][:3]] + sos[0][3:]
    return sos

######################################################################
# Notch (scipy.signal.iirnotch, then tf2sos)
######################################################################

def notch(freq, quality, fs):
    if not 0. < freq < fs / 2.:
        raise ValueError("notch frequency %s must be between 0 and half"
                         " the sample rate (%s)" % (freq, fs / 2.))
    if quality <= 0.:
        raise ValueError("notch quality must be positive, not %s"
                         % (quality,))
    w0 = 2. * freq / fs
    beta = math.tan(math.pi * (w0 / quality) / 2.)
    gain = 1. / (1. + beta)
    c = math.cos(math.pi * w0)
    return [gain, -2. * gain * c, gain, 1., -2. * gain * c, 2. * gain - 1.]

######################################################################
# Initial state and zero-phase filtering
######################################################################

# scipy.signal.sosfilt_zi: the state of each section (transposed direct
# form II) in steady state for a constant input of 1
def sosfilt_zi(sos):
    zi = []
    scale = 1.
    for b0, b1, b2, a0, a1, a2 in sos:
        if a0 != 1.:
            b0, b1, b2, a1, a2 = b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0
        dc = (b0 + b1 + b2) / (1. + a1 + a2)
        zi.append([scale * (b1 + b2 - (a1 + a2) * dc),
                   scale * (b2 - a2 * dc)])
        scale *= dc
    return zi

def _sosfilt(sos, data, zi):
    out = list(data)
    for (b0, b1, b2, a0, a1, a2), (z0, z1) in zip(sos, zi):
        for n, x in enumerate(out):
            y = b0 * x + z0
            z0 = b1 * x - a1 * y + z1
            z1 = b2 * x - a2 * y
            out[n] = y
    return out

# scipy.signal.sosfiltfilt with its default odd padding
def sosfiltfilt(sos, data):
    import numpy
    x = [float(v) for v in data]
    ntaps = 2 * len(sos) + 1
    ntaps -= min(sum(1 for s in sos if s[2] == 0.),
                 sum(1 for s in sos if s[5] == 0.))
    edge = 3 * ntaps
    if len(x) <= edge:
        raise ValueError("filtfilt needs more than %d samples, got %d"
                         % (edge, len(x)))
    ext = ([2. * x[0] - v for v in x[edge:0:-1]] + x
           + [2. * x[-1] - v for v in x[-2:-edge - 2:-1]])
    zi = sosfilt_zi(sos)
    y = _sosfilt(sos, ext, [[s * ext[0] for s in z] for z in zi])
    y.reverse()
    y = _sosfilt(sos, y, [[s * y[0] for s in z] for z in zi])
    y.reverse()
    return numpy.array(y[edge:-edge])
