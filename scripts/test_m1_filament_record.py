#!/usr/bin/env python3
# KAN-9485: the loaded filament record, the save_variables variable
# muon_filament, and the macros that write it: MUON_SET_FILAMENT,
# MUON_CLEAR_FILAMENT, the migration of the legacy muon_material* variables,
# and the unload and runout hooks (core/M1/macros/filament.cfg).
#
#   python3 scripts/test_m1_filament_record.py   (or: pytest <this file>)
#
# Offline, no hardware, Linux only. Like test_m1_led_modes.py, whose rig it
# reuses: the shipped filament.cfg is read by klippy's ConfigFileReader and
# runs through klippy's own GCodeDispatch, GCodeMacro, DelayedGcode and
# SaveVariables, so Klipper's Jinja environment, its render-then-run order
# and SAVE_VARIABLE's literal_eval are the real ones, and the variables
# file on disk is what a client would read back. Motion, heaters and prompts
# are stubbed. Nothing here moves a motor.
import ast
import configparser
import logging
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_m1_led_modes import (  # noqa: E402
    FakeConfig, M1Leds, Status, _ErrorLog)
import gcode  # noqa: E402

LEGACY_KEYS = ('muon_material', 'muon_material_colour',
               'muon_material_color')


def record(loaded=True, material='PLA', colour='#E8A53B', name=None,
           source='user'):
    return {'v': 1, 'loaded': loaded, 'material': material,
            'colour': colour, 'name': name, 'brand': None,
            'remaining_g': None, 'source': source}


class FilamentTestCase(unittest.TestCase):
    # What the file holds before klippy starts, as literals.
    seed = None
    sensor = None   # None: no toolhead filament sensor object

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = os.path.join(tmp.name, 'variables.cfg')
        if self.seed:
            vf = configparser.ConfigParser()
            vf.add_section('Variables')
            for key, value in self.seed.items():
                vf.set('Variables', key, repr(value))
            with open(self.path, 'w') as f:
                vf.write(f)
        self.log = _ErrorLog()
        logging.getLogger().addHandler(self.log)
        self.addCleanup(logging.getLogger().removeHandler, self.log)
        self.rig = M1Leds(self.path)
        printer = self.rig.printer
        printer.add_object('mcu toolhead',
                           Status({'non_critical_disconnected': False}))
        if self.sensor is not None:
            printer.add_object(
                'filament_switch_sensor filament_sensor_toolhead',
                Status({'filament_detected': self.sensor,
                        'enabled': True}))
        # Every SAVE_VARIABLE, by name, in order.
        self.writes = []
        saver = printer.lookup_object('save_variables')
        real = saver.cmd_SAVE_VARIABLE

        def spy(gcmd):
            self.writes.append(gcmd.get('VARIABLE'))
            real(gcmd)
        self.rig.gcode.register_command('SAVE_VARIABLE', None)
        self.rig.gcode.register_command('SAVE_VARIABLE', spy)

    def tearDown(self):
        # A delayed_gcode swallows its errors into the log.
        self.assertEqual(self.rig.errors(), [])
        self.assertEqual(self.log.records, [])
        self.assertEqual(self.rig.printer.shutdowns, [])

    def run_(self, script):
        self.rig.run(script)

    def fails(self, script, *words):
        """script raises, saying words; and writes nothing."""
        before = list(self.writes)
        with self.assertRaises(gcode.CommandError) as cm:
            self.rig.run(script)
        for word in words:
            self.assertIn(word, str(cm.exception))
        self.assertEqual(self.writes, before, 'a failed command wrote')
        self.rig.responses.clear()
        self.log.records.clear()

    def saved(self):
        """What the variables file holds, parsed as a client would."""
        vf = configparser.ConfigParser()
        vf.read(self.path)
        if not vf.has_section('Variables'):
            return {}
        return {k: ast.literal_eval(v) for k, v in vf.items('Variables')}

    def rec(self):
        return self.saved().get('muon_filament')

    def status_rec(self):
        """What a subscriber to save_variables is sent."""
        status = self.rig.printer.lookup_object('save_variables')
        return status.get_status(0.)['variables'].get('muon_filament')


class HarnessCanFail(FilamentTestCase):
    def test_the_spy_sees_writes_and_the_file_is_read_back(self):
        self.run_('SAVE_VARIABLE VARIABLE=probe VALUE=1')
        self.assertEqual(self.writes, ['probe'])
        self.assertEqual(self.saved(), {'probe': 1})

    def test_an_unknown_macro_is_seen(self):
        self.run_('MUON_NO_SUCH_MACRO')
        self.assertTrue(self.rig.errors())
        self.rig.responses.clear()


class SetFilament(FilamentTestCase):
    def test_sets_the_whole_record(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        self.assertEqual(self.rec(), record())
        # What a subscriber sees is the same dict.
        self.assertEqual(self.status_rec(), record())

    def test_the_record_is_one_write_then_the_legacy_mirror(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        self.assertEqual(self.writes, [
            'muon_filament', 'muon_material', 'muon_material_colour'])
        saved = self.saved()
        # Old panel and Control builds: the material, colour without '#'.
        self.assertEqual(saved['muon_material'], 'PLA')
        self.assertEqual(saved['muon_material_colour'], 'E8A53B')

    def test_colour_with_a_hash_and_any_case(self):
        for given in ('"#e8a53b"', '"#E8A53B"', 'e8a53b', 'E8A53B',
                      "'#e8A53b'"):
            self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=%s' % given)
            self.assertEqual(self.rec()['colour'], '#E8A53B', given)

    def test_the_american_spelling_is_accepted(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOR=00ff7f')
        self.assertEqual(self.rec()['colour'], '#00FF7F')

    def test_an_unquoted_hash_is_an_error_not_an_unknown_colour(self):
        # shlex cuts the rest of the line at '#': COLOUR arrives empty.
        self.fails('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=#E8A53B',
                   'COLOUR', 'quote')

    def test_material_is_upper_cased_and_free_text(self):
        for given, want in (('pla', 'PLA'), ('PETG-CF', 'PETG-CF'),
                            ('pla+', 'PLA+'), ('PC+ABS', 'PC+ABS'),
                            ('Nylon.6', 'NYLON.6'), ('X' * 16, 'X' * 16)):
            self.run_('MUON_SET_FILAMENT MATERIAL=%s COLOUR=112233' % given)
            self.assertEqual(self.rec()['material'], want)

    def test_colour_is_optional_and_then_unknown(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=ABS')
        self.assertEqual(self.rec(), record(material='ABS', colour=None))
        self.assertEqual(self.saved()['muon_material_colour'], '')

    def test_name_and_source(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B '
                  'NAME="Prusament Galaxy (1 kg)" SOURCE=spool')
        self.assertEqual(self.rec(), record(
            name='Prusament Galaxy (1 kg)', source='spool'))

    def test_loaded_is_always_true_here(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B LOADED=0')
        self.assertIs(self.rec()['loaded'], True)

    def test_a_new_spool_replaces_the_old_record_whole(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B '
                  'NAME=Old SOURCE=file')
        self.run_('MUON_SET_FILAMENT MATERIAL=PETG')
        self.assertEqual(self.rec(), record(material='PETG', colour=None))

    def test_bad_input_names_the_field_and_writes_nothing(self):
        for script, words in (
                ('MUON_SET_FILAMENT', ('MATERIAL',)),
                ('MUON_SET_FILAMENT COLOUR=E8A53B', ('MATERIAL',)),
                ('MUON_SET_FILAMENT MATERIAL=""', ('MATERIAL',)),
                ('MUON_SET_FILAMENT MATERIAL=' + 'X' * 17, ('MATERIAL',)),
                ('MUON_SET_FILAMENT MATERIAL="PL A"', ('MATERIAL',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53', ('COLOUR',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53BB', ('COLOUR',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=GGGGGG', ('COLOUR',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=red', ('COLOUR',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=""', ('COLOUR',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA SOURCE=cloud', ('SOURCE',)),
                ('MUON_SET_FILAMENT MATERIAL=PLA NAME=' + 'n' * 41,
                 ('NAME',))):
            with self.subTest(script=script):
                self.fails(script, *words)
        self.assertEqual(self.saved(), {})

    def test_a_bad_set_keeps_the_record_that_was_there(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        self.fails('MUON_SET_FILAMENT MATERIAL=PETG COLOUR=nope', 'COLOUR')
        self.assertEqual(self.rec(), record())

    def test_values_that_would_break_the_literal_are_refused(self):
        # SAVE_VARIABLE literal_evals its value: a quote, a backslash, a
        # brace or a semicolon in a string must not reach it.
        for field in ('MATERIAL=PLA"x', "MATERIAL=PLA'x", 'MATERIAL="PLA\\\\x"',
                      'MATERIAL="PLA;M112"', 'MATERIAL=PLA%s',
                      'MATERIAL=PLA COLOUR=E8A53B NAME="a\'b"',
                      'MATERIAL=PLA COLOUR=E8A53B NAME=\'a"b\'',
                      'MATERIAL=PLA COLOUR=E8A53B NAME="a\\\\b"',
                      'MATERIAL=PLA COLOUR=E8A53B NAME="a{b}"',
                      'MATERIAL=PLA COLOUR=E8A53B NAME="a%sb"',
                      'MATERIAL=PLA COLOUR=E8A53B NAME="a__import__b#"'):
            with self.subTest(field=field):
                before = list(self.writes)
                try:
                    self.rig.run('MUON_SET_FILAMENT ' + field)
                except gcode.CommandError:
                    pass
                self.rig.responses.clear()
                self.log.records.clear()
                self.assertEqual(self.writes, before)
        self.assertEqual(self.saved(), {})


class ClearFilament(FilamentTestCase):
    def test_clear_keeps_material_colour_and_name(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B '
                  'NAME="Galaxy" SOURCE=spool')
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.rec(), record(
            loaded=False, name='Galaxy', source='spool'))

    def test_clear_does_not_touch_the_legacy_variables(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        del self.writes[:]
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.writes, ['muon_filament'])
        self.assertEqual(self.saved()['muon_material'], 'PLA')

    def test_clear_of_an_already_clear_record_writes_nothing(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        self.run_('MUON_CLEAR_FILAMENT')
        del self.writes[:]
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.writes, [])
        self.assertIs(self.rec()['loaded'], False)

    def test_clear_with_nothing_recorded_writes_nothing(self):
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.writes, [])
        self.assertEqual(self.saved(), {})

    def test_set_after_clear_loads_again(self):
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B')
        self.run_('MUON_CLEAR_FILAMENT')
        self.run_('MUON_SET_FILAMENT MATERIAL=ABS COLOUR=000000')
        self.assertEqual(self.rec(), record(material='ABS',
                                            colour='#000000'))


class ClearHandEditedRecord(FilamentTestCase):
    seed = {'muon_filament': {
        'v': 1, 'loaded': True, 'material': "P'L\"A;", 'colour': '#e8a53b',
        'name': 'a\\b\'c"d;e#f', 'brand': 'x', 'remaining_g': 12.5,
        'source': 'nonsense'}}

    def test_an_unload_never_fails_on_what_the_file_holds(self):
        # The values are cleaned, not refused: an unload has already
        # happened by the time this runs.
        self.run_('MUON_CLEAR_FILAMENT')
        rec = self.rec()
        self.assertIs(rec['loaded'], False)
        self.assertEqual(rec['material'], 'PLA')
        self.assertEqual(rec['colour'], '#E8A53B')
        self.assertEqual(rec['name'], 'abcdef')
        self.assertEqual(rec['source'], 'user')


class ClearControlCharacters(FilamentTestCase):
    # A raw SAVE_VARIABLE can store a newline or other control character;
    # UNLOAD_FILAMENT must still finish and the record must be cleared.
    seed = {'muon_material': 'PL\nA\r\x01', 'muon_material_colour': 'e8a53b\n'}

    def test_unload_with_a_legacy_newline_completes(self):
        self.run_('UNLOAD_FILAMENT TEMP=250')
        self.assertEqual(self.log.records, [])
        self.assertEqual(self.rec(), record(loaded=False))


class ClearRecordControlCharacters(FilamentTestCase):
    seed = {'muon_filament': {
        'v': 1, 'loaded': True, 'material': 'PL\nA', 'colour': '#e8a5\r3b',
        'name': 'Sp\x00o\to\nl', 'source': 'user'}}

    def test_clear_strips_control_characters(self):
        self.run_('MUON_CLEAR_FILAMENT')
        rec = self.rec()
        self.assertIs(rec['loaded'], False)
        self.assertEqual(rec['material'], 'PLA')
        self.assertEqual(rec['name'], 'Spool')


class ClearNonStringFields(FilamentTestCase):
    seed = {'muon_filament': {'v': 1, 'loaded': True, 'material': 5,
                              'colour': None, 'name': None}}

    def test_non_strings_become_unknown(self):
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.rec(), record(
            loaded=False, material=None, colour=None))


class MigrateAtBoot(FilamentTestCase):
    sensor = True

    def boot(self):
        self.rig.wait(5)   # the delayed_gcode, initial_duration 4


class MigrateNothingToMigrate(MigrateAtBoot):
    def test_no_record_and_no_legacy_variables_writes_nothing(self):
        self.boot()
        self.assertEqual(self.writes, [])
        self.assertEqual(self.saved(), {})


class MigrateLegacyLoaded(MigrateAtBoot):
    seed = {'muon_material': 'PETG', 'muon_material_colour': 'e8a53b'}

    def test_folds_the_legacy_variables_into_the_record(self):
        self.boot()
        self.assertEqual(self.rec(), record(material='PETG'))
        self.assertEqual(self.writes, ['muon_filament'])
        # The legacy variables stay, for the old builds.
        saved = self.saved()
        self.assertEqual(saved['muon_material'], 'PETG')
        self.assertEqual(saved['muon_material_colour'], 'e8a53b')

    def test_it_runs_once(self):
        self.boot()
        del self.writes[:]
        self.rig.run('_MUON_FILAMENT_MIGRATE')
        self.rig.wait(60)
        self.assertEqual(self.writes, [])


class MigrateLegacyNoFilament(MigrateAtBoot):
    sensor = False
    seed = {'muon_material': 'PLA', 'muon_material_colour': 'ffffff'}

    def test_the_sensor_says_loaded(self):
        self.boot()
        self.assertEqual(self.rec(), record(
            loaded=False, colour='#FFFFFF'))


class MigrateLegacyNoSensor(MigrateAtBoot):
    sensor = None
    seed = {'muon_material': 'PLA', 'muon_material_colour': 'ffffff'}

    def test_no_sensor_means_loaded(self):
        self.boot()
        self.assertEqual(self.rec(), record(colour='#FFFFFF'))


class MigrateQuotedAndAmerican(MigrateAtBoot):
    # Older writers stored the quotes (and a '#') as part of the string.
    seed = {'muon_material': '"pla+"', 'muon_material_color': "'#AbCdEf'"}

    def test_cleans_the_values_and_reads_the_us_spelling(self):
        self.boot()
        self.assertEqual(self.rec(), record(
            material='PLA+', colour='#ABCDEF'))


class MigrateColourWins(MigrateAtBoot):
    seed = {'muon_material': 'PLA', 'muon_material_colour': '112233',
            'muon_material_color': '445566'}

    def test_colour_before_color(self):
        self.boot()
        self.assertEqual(self.rec()['colour'], '#112233')


class MigrateJunk(MigrateAtBoot):
    seed = {'muon_material': 'not a material at all', 'muon_material_colour':
            'purple'}

    def test_invalid_values_become_unknown_and_never_error(self):
        self.boot()
        self.assertEqual(self.rec(), record(material=None, colour=None))


class MigrateColourOnly(MigrateAtBoot):
    seed = {'muon_material_colour': '010203'}

    def test_a_colour_alone_is_kept(self):
        self.boot()
        self.assertEqual(self.rec(), record(material=None,
                                            colour='#010203'))


class MigrateNonStrings(MigrateAtBoot):
    seed = {'muon_material': 7, 'muon_material_colour': None}

    def test_nothing_usable_writes_nothing(self):
        self.boot()
        self.assertEqual(self.writes, [])


class MigrateLeavesARecordAlone(MigrateAtBoot):
    seed = {'muon_filament': record(material='ABS', colour='#000000'),
            'muon_material': 'PLA', 'muon_material_colour': 'ffffff'}

    def test_an_existing_record_wins(self):
        self.boot()
        self.assertEqual(self.writes, [])
        self.assertEqual(self.rec(), record(material='ABS',
                                            colour='#000000'))


class ClearMigratesFirst(FilamentTestCase):
    seed = {'muon_material': 'PLA', 'muon_material_colour': 'e8a53b'}

    def test_unloading_a_printer_that_never_booted_the_migration(self):
        # The boot timer has not fired (it is 4 s): the unload still keeps
        # the material the legacy variables held.
        self.run_('MUON_CLEAR_FILAMENT')
        self.assertEqual(self.rec(), record(loaded=False))
        self.assertEqual(self.writes, ['muon_filament'])


class UnloadAndRunout(FilamentTestCase):
    def setUp(self):
        FilamentTestCase.setUp(self)
        self.run_('MUON_SET_FILAMENT MATERIAL=PLA COLOUR=E8A53B NAME=Spool')

    def test_unload_filament_records_it(self):
        self.run_('UNLOAD_FILAMENT TEMP=250')
        self.assertEqual(self.rec(), record(loaded=False, name='Spool'))
        self.assertIn('M104', self.rig.commands())

    def test_a_failed_unload_leaves_the_record_loaded(self):
        # The hot end never heats: TEMPERATURE_WAIT raising ends the macro
        # before the clear.
        def boom(gcmd):
            raise gcmd.error('heater fault')
        self.rig.gcode.register_command('TEMPERATURE_WAIT', None)
        self.rig.gcode.register_command('TEMPERATURE_WAIT', boom)
        with self.assertRaises(gcode.CommandError):
            self.rig.run('UNLOAD_FILAMENT TEMP=250')
        self.rig.responses.clear()
        self.log.records.clear()
        self.assertIs(self.rec()['loaded'], True)

    def test_runout_records_it(self):
        self.run_('_FILAMENT_RUNOUT')
        self.assertEqual(self.rec(), record(loaded=False, name='Spool'))

    def test_the_runout_prompt_is_still_shown(self):
        self.run_('_FILAMENT_RUNOUT')
        self.assertIn('MACHINE_PAUSE_REASON REASON=filament_out',
                      [c for c in self.rig.stubbed])

    def test_a_toolhead_dropping_off_is_not_a_runout(self):
        self.rig.printer.add_object(
            'mcu toolhead', Status({'non_critical_disconnected': True}))
        self.run_('_FILAMENT_RUNOUT')
        self.assertIs(self.rec()['loaded'], True)

    def test_runout_unload_ends_cleared(self):
        self.run_('_RUNOUT_UNLOAD')
        self.assertIs(self.rec()['loaded'], False)


class FullPurgeRecordsWhatItIsTold(FilamentTestCase):
    def setUp(self):
        FilamentTestCase.setUp(self)
        for name in ('M106.1', 'PA_TEST_BEGIN', 'PA_TEST_END', 'M105',
                     'NOZZLE_WIPE_SMART', 'G28',
                     'SET_KINEMATIC_POSITION', '_HOTEND_FAN_GUARD'):
            if name not in self.rig.gcode.gcode_handlers:
                self.rig.gcode.register_command(name, self.rig._stub)
        self.rig.printer.lookup_object('toolhead').status[
            'axis_maximum'] = {'x': 200., 'y': 180., 'z': 180., 'e': 0.}

    def test_a_purge_with_a_material_records_it(self):
        self.run_('FILAMENT_INSERT_FULL_PURGE TEMP=230 MATERIAL=petg '
                  'COLOUR=0A0B0C')
        self.assertEqual(self.rec(), record(material='PETG',
                                            colour='#0A0B0C'))

    def test_a_purge_with_nothing_said_records_nothing(self):
        self.run_('FILAMENT_INSERT_FULL_PURGE TEMP=230')
        self.assertEqual(self.writes, [])


class ClientAllowlist(unittest.TestCase):
    """The [muon_guard] client_allow lines for the two macros."""

    def setUp(self):
        from extras import muon_guard
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        text = open(os.path.join(root, 'core', 'M1', 'core.cfg'),
                    encoding='utf-8').read()
        import re
        section = re.search(r'^\[muon_guard\]\n(.*?)(?=^\[|\Z)', text,
                            re.S | re.M).group(1)
        body = section[section.index('client_allow:') + len('client_allow:'):]
        lines = []
        for line in body.split('\n'):
            line = line.split(' #')[0].rstrip() if ' #' in line else line
            if line.strip() and not line.strip().startswith('#'):
                lines.append(line.strip())
        self.muon_guard = muon_guard
        self.rules = muon_guard.parse_allowlist(lines, ValueError)

    def allowed(self, name, **params):
        return any(self.muon_guard.rule_matches(r, params)
                   for r in self.rules[name])

    def test_set_filament(self):
        self.assertTrue(self.allowed('MUON_SET_FILAMENT', MATERIAL='PLA',
                                     COLOUR='E8A53B'))
        self.assertTrue(self.allowed('MUON_SET_FILAMENT', MATERIAL='petg-cf',
                                     COLOUR='#e8a53b', SOURCE='spool',
                                     NAME='Galaxy (1 kg)'))
        self.assertTrue(self.allowed('MUON_SET_FILAMENT', MATERIAL='PLA'))

    def test_set_filament_refuses_what_the_macro_would(self):
        for params in ({'MATERIAL': 'P' * 17}, {'MATERIAL': 'PL A'},
                       {'MATERIAL': 'PLA', 'COLOUR': 'red'},
                       {'MATERIAL': 'PLA', 'SOURCE': 'cloud'},
                       {'MATERIAL': 'PLA', 'NAME': "a'b"},
                       {'MATERIAL': 'PLA', 'LOADED': '0'},
                       {'MATERIAL': 'PLA', 'LENIENT': '1'},
                       {'MATERIAL': 'PLA', 'LEGACY': '0'}):
            self.assertFalse(self.allowed('MUON_SET_FILAMENT', **params),
                             params)

    def test_clear_filament_takes_no_parameters(self):
        self.assertTrue(self.allowed('MUON_CLEAR_FILAMENT'))
        self.assertFalse(self.allowed('MUON_CLEAR_FILAMENT', LOADED='1'))

    def test_the_internal_macros_are_not_for_clients(self):
        for name in ('_MUON_FILAMENT_WRITE', '_MUON_FILAMENT_MIGRATE',
                     '_MUON_FILAMENT_UNLOADED'):
            self.assertNotIn(name, self.rules)


if __name__ == '__main__':
    unittest.main()
