"""The MCU trigger filters, modelled with scipy (Butterworth sections, as
klippy/extras/trigger_analog.py designs them), for replaying captures.

design(drift_hz, drift_order, buzz_hz, buzz_order) -> sos or None
run(sos, x) -> the filtered signal relative to x[0] (the tare), started in
               steady state on x[0], as the MCU starts from its zero.
"""
import numpy as np
import scipy.signal as sg

FS = 1938.


def design(drift=None, dorder=2, buzz=None, border=2, fs=FS):
    sos = []
    if drift:
        sos.append(sg.butter(dorder, drift, 'highpass', fs=fs, output='sos'))
    if buzz:
        sos.append(sg.butter(border, buzz, 'lowpass', fs=fs, output='sos'))
    return np.vstack(sos) if sos else None


def run(sos, x):
    x = np.asarray(x, dtype=float) - float(x[0])
    if sos is None:
        return x
    y, _ = sg.sosfilt(sos, x, zi=sg.sosfilt_zi(sos) * x[0])
    return y
