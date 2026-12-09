"""sos_design: the filter design trigger_analog sends to the MCU, without
SciPy on the printer.

The design must match scipy.signal's exactly: the same sections in the same
order with the gain in the same place, so that the 32-bit fixed-point
coefficients the MCU receives are identical. The SciPy comparisons need
scipy, which scripts/tests-requirements.txt installs for CI (and which the
printer no longer has); the fixed M1 values below run without it.

    python3 test/sos_design/test_sos_design.py
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'klippy'))
from extras import sos_design, trigger_analog  # noqa: E402

try:
    import numpy
    import scipy.signal as signal
except ImportError:
    signal = None

COEFF_FRAC_BITS = (24, 27, 29, 30)
RATES = (100, 250, 330, 600, 660, 1000, 2000, 4000)
FRACTIONS = (0.0005, 0.001, 0.005, 0.02, 0.1, 0.3, 0.45)


def fixed(sos, frac_bits):
    # As MCU_SosFilter._convert_filter: column 3 (a0, always 1) is not sent
    return [[trigger_analog.to_fixed_32(c, frac_bits)
             for i, c in enumerate(section) if i != 3] for section in sos]


def rel_err(mine, ref):
    mine = numpy.asarray(mine, dtype=float)
    ref = numpy.asarray(ref, dtype=float)
    assert mine.shape == ref.shape, (mine.shape, ref.shape)
    scale = max(1e-30, float(numpy.max(numpy.abs(ref))))
    return float(numpy.max(numpy.abs(mine - ref))) / scale


class ConfigError(Exception):
    pass


class M1DriftFilter(unittest.TestCase):
    # The M1's only filter: [load_cell_probe] drift_filter_cutoff_frequency
    # 1.0, drift_filter_delay 2, on muon_ads1220 at its 2000 samples/s.
    # Values from scipy 1.16.3, with 29 fraction bits as trigger_analog uses.

    def test_coefficients_as_the_mcu_receives_them(self):
        design = trigger_analog.DigitalFilter(2000, ConfigError,
                                              highpass=1.0, highpass_order=2)
        self.assertEqual(fixed(design.get_filter_sections(), 29),
                         [[535679608, -1071359216, 535679608,
                           -1071356573, 534490948]])

    def test_initial_state(self):
        design = trigger_analog.DigitalFilter(2000, ConfigError,
                                              highpass=1.0, highpass_order=2)
        (z0, z1), = design.get_initial_state()
        self.assertAlmostEqual(z0, -0.9977810241128646, places=10)
        self.assertAlmostEqual(z1, 0.9977810241128205, places=10)

    def test_no_filter_needs_nothing(self):
        design = trigger_analog.DigitalFilter(2000, ConfigError)
        self.assertEqual(design.get_filter_sections(), [])
        self.assertEqual(design.get_initial_state(), [])

    def test_a_bad_frequency_is_a_config_error(self):
        # (a frequency of 0 or None means no such stage, as upstream)
        for kwargs in ({'highpass': 1500.}, {'lowpass': 1000.},
                       {'notches': [1000.]}, {'notches': [-5.]},
                       {'lowpass': 50., 'lowpass_order': 0}):
            with self.assertRaises(ConfigError):
                trigger_analog.DigitalFilter(2000, ConfigError, **kwargs)


@unittest.skipIf(signal is None, "scipy is not installed")
class MatchesScipy(unittest.TestCase):

    def test_butterworth(self):
        for fs in RATES:
            for order in range(1, 7):
                for frac in FRACTIONS:
                    for btype in ('lowpass', 'highpass'):
                        f = fs * frac
                        ref = signal.butter(order, Wn=f, btype=btype, fs=fs,
                                            output='sos')
                        mine = sos_design.butter(order, f, btype, fs)
                        msg = (fs, order, f, btype)
                        self.assertLess(rel_err(mine, ref), 1e-12, msg)
                        for bits in COEFF_FRAC_BITS:
                            if numpy.max(numpy.abs(ref)) * 2 ** bits \
                                    >= 2 ** 31:
                                continue
                            self.assertEqual(fixed(mine, bits),
                                             fixed(ref.tolist(), bits), msg)

    def test_notch(self):
        for fs in RATES:
            for frac in (0.01, 0.05, 0.25, 0.4):
                for q in (0.5, 2., 10.):
                    b, a = signal.iirnotch(fs * frac, Q=q, fs=fs)
                    ref = signal.tf2sos(b, a)
                    mine = [sos_design.notch(fs * frac, q, fs)]
                    self.assertLess(rel_err(mine, ref), 1e-12, (fs, frac, q))
                    if numpy.max(numpy.abs(ref)) * 2 ** 29 >= 2 ** 31:
                        continue  # a notch wider than the band: unusable
                    self.assertEqual(fixed(mine, 29), fixed(ref.tolist(), 29))

    def chains(self):
        # (fs, highpass, order, lowpass, order, notches) as DigitalFilter
        # builds them: the M1's, upstream's eddy current tap, and mixtures
        return ((2000, 1.0, 2, None, 1, []), (660, 1.0, 2, 100., 2, [50.]),
                (250, None, 1, 25., 4, []), (1000, .5, 3, 80., 3, [120.]),
                (2000, 2., 1, 300., 5, [50., 60., 100.]))

    def scipy_chain(self, fs, hp, hpo, lp, lpo, notches):
        sos = []
        if hp:
            sos.extend(signal.butter(hpo, Wn=hp, btype='highpass', fs=fs,
                                     output='sos'))
        if lp:
            sos.extend(signal.butter(lpo, Wn=lp, btype='lowpass', fs=fs,
                                     output='sos'))
        for nf in notches:
            b, a = signal.iirnotch(nf, Q=2., fs=fs)
            sos.append(signal.tf2sos(b, a)[0])
        return numpy.array(sos)

    def test_digital_filter_chains(self):
        rng = numpy.random.default_rng(1)
        for fs, hp, hpo, lp, lpo, notches in self.chains():
            design = trigger_analog.DigitalFilter(
                fs, ConfigError, highpass=hp, highpass_order=hpo,
                lowpass=lp, lowpass_order=lpo, notches=notches)
            ref = self.scipy_chain(fs, hp, hpo, lp, lpo, notches)
            msg = (fs, hp, hpo, lp, lpo, notches)
            self.assertEqual(fixed(design.get_filter_sections(), 29),
                             fixed(ref.tolist(), 29), msg)
            self.assertLess(rel_err(design.get_initial_state(),
                                    signal.sosfilt_zi(ref)), 1e-10, msg)
            data = numpy.cumsum(rng.normal(size=500)) + 1000.
            self.assertLess(rel_err(design.filtfilt(data),
                                    signal.sosfiltfilt(ref, data)), 1e-9, msg)

    def test_derivative_filter_state(self):
        design = trigger_analog.DigitalFilter(250, ConfigError, lowpass=25.,
                                              lowpass_order=4)
        deriv = trigger_analog.DerivativeFilter(design)
        ref = self.scipy_chain(250, None, 1, 25., 4, [])
        self.assertEqual(len(deriv.get_filter_sections()), len(ref) + 1)
        self.assertLess(rel_err(deriv.get_initial_state()[:-1],
                                signal.sosfilt_zi(ref)), 1e-10)


if __name__ == '__main__':
    unittest.main()
