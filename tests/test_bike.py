import io
import json
from pathlib import Path
import queue
import struct
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import bike
from config_contract import FIELDS, FIELDS_V5, ConfigMetadata, field_scale


def metadata(values, revision=3):
    rows = []
    digest = 2166136261
    for name in FIELDS_V5:
        value = values[name]
        scale = field_scale(name)
        packed = struct.pack('<f', value / scale)
        si = struct.unpack('<f', packed)[0]
        bits = struct.unpack('<I', packed)[0]
        for byte in (packed if si else b'\0\0\0\0'):
            digest = ((digest ^ byte) * 16777619) & 0xffffffff
        rows.append(f'# cfg {name}={si * scale:.9g} bits={bits:08x}')
    return [f'# config version=5 revision={revision} id={digest:08x} fields=32', *rows]


class Port:
    def __init__(self):
        self.values = dict.fromkeys(FIELDS_V5, 0.0)
        self.values.update({'dynamic.k': 100, 'dynamic.rate_low': 10.5,
                            'dynamic.rate_high': 8, 'dynamic.cutoff_hz': 1.5,
                            'filter.rate.cutoff_hz': 8, 'reference.trim_deg': .123})
        self.draft = None
        self.revision = 3
        self.pending = b''
        self.sent = []
        self.reject = None
        self.revision_conflict = False
        self.tamper = False

    def write(self, wire):
        request, command = wire.decode().strip().split(' ', 1)
        request = request[1:]
        self.sent.append(command)
        meta = metadata(self.values, self.revision)
        digest = meta[0].split('id=')[1].split()[0]
        reply = f'# R id={request} result=ok revision={self.revision} id={digest} draft_source={2 if self.draft else 0}\n'
        if command == self.reject:
            reply = f'# R id={request} result=error code=TEST_REJECT\n'
        elif command == 'param show':
            reply += '\n'.join(meta) + f'\n# R id={request} result=end\n'
        elif command == 'param begin':
            self.draft = self.values.copy()
            if self.revision_conflict:
                reply = reply.replace(f'revision={self.revision}', 'revision=99')
        elif command.startswith('param set '):
            _, _, name, value = command.split()
            self.draft[name] = float(value)
        elif command == 'param apply':
            self.values, self.draft = self.draft, None
            self.revision += 1
            if self.tamper:
                self.values['pid.rate.ki'] = 2
        elif command == 'param cancel':
            self.draft = None
        self.pending += reply.encode()

    def read(self, _):
        data, self.pending = self.pending[:29], self.pending[29:]
        return data


class BikeTests(unittest.TestCase):
    def test_joint_feedback_profile(self):
        self.assertEqual(bike.assignments(['lqr.feedback_profile=1']),{'lqr.feedback_profile':1})
        self.assertEqual(bike.assignments(['lqr.feedback_profile=2']),{'lqr.feedback_profile':2})
        self.assertEqual(bike.assignments(['lqr.feedback_profile=3']),{'lqr.feedback_profile':3})
        for v in ('-1','.5','4','nan'):
            with self.assertRaises(ValueError):bike.assignments(['lqr.feedback_profile='+v])

    def test_slow_dependencies_follow_selected_controller(self):
        for args, current in ((['lqr=on','slow=on','mode=off'],None),
                              (['slow=on'],{'lqr.mode':2,'dynamic.mode':0})):
            changes=bike.assignments(args,current=current)
            self.assertNotEqual(changes.get('dynamic.mode'),2)
            self.assertEqual(changes['filter.rate.mode'],2)
        self.assertEqual(bike.assignments(['slow=on'],current={'lqr.mode':0})['dynamic.mode'],2)
        with self.assertRaises(ValueError):
            bike.assignments(['slow=on','mode=off'],current={'lqr.mode':0})

    def test_parameter_roles_separate_shared_limits_from_legacy(self):
        from bike_view import field_role
        values={'lqr.mode':2,'equilibrium.mode':2}
        self.assertIn('不决定 LQR',field_role('dynamic.k',values))
        self.assertIn('不决定 LQR',field_role('pid.rate.kp',values))
        self.assertEqual(field_role('limit.torque_nm',values),'实际控制共用')
        self.assertIn('不生效',field_role('slow.ki',values))

    def test_options_before_and_after_action(self):
        for argv in (['--port', 'COM7', '--out', 'batch', 'show'],
                     ['show', '--port', 'COM7', '--out', 'batch']):
            args = bike.parser().parse_args(argv)
            self.assertEqual((args.port, args.out, args.baud), ('COM7', Path('batch'), 921600))
        args = bike.parser().parse_args(['--port', 'COM7', 'show', '--port', 'COM8'])
        self.assertEqual(args.port, 'COM8')

    def test_offline_help_and_dictionary_do_not_connect(self):
        with mock.patch.object(bike, 'open_port') as open_port, mock.patch('sys.stdout', new=io.StringIO()) as output:
            bike.main([])
            bike.main(['fields', '--group', 'dynamic'])
        open_port.assert_not_called()
        self.assertIn('dynamic.rate_low', output.getvalue())
        self.assertNotIn('periodic', output.getvalue())
        self.assertIn('Nm/(rad/s)', output.getvalue())

    def test_dry_run_never_writes_or_starts_capture(self):
        for action in ('set', 'record', 'load'):
            port = Port()
            with tempfile.TemporaryDirectory() as folder:
                output_dir = Path(folder)/'must_not_exist'
                if action == 'load':
                    saved = Path(folder)/'config.json'
                    bike.export_config(saved, bike.Console(Port()).snapshot())
                    argv = ['load', str(saved)]
                else:
                    argv = ['set', 'mode=shadow'] if action == 'set' else ['record', '--moving', '--set', 'mode=shadow']
                manager = mock.MagicMock()
                manager.__enter__.return_value = port
                with mock.patch.object(bike, 'open_port', return_value=manager), mock.patch('sys.stdout', new=io.StringIO()) as output:
                    bike.main([*argv, '--dry-run', '--out', str(output_dir)])
                self.assertEqual(port.sent, ['param show'])
                self.assertFalse(output_dir.exists())
                if action != 'load':
                    self.assertIn('filter.rate.mode', output.getvalue())

    def test_invalid_progress_rejected_before_connecting(self):
        for interval in ('-1', 'nan', 'inf'):
            with mock.patch.object(bike, 'open_port') as open_port, mock.patch('sys.stderr', new=io.StringIO()):
                with self.assertRaises(SystemExit):
                    bike.main(['record', '--progress', interval])
                open_port.assert_not_called()

    def test_record_note_saved_and_progress_callback_passed(self):
        config = bike.Console(Port()).snapshot()
        with tempfile.TemporaryDirectory() as folder:
            args = bike.parser().parse_args(['record', '--seconds', '10', '--out', folder,
                                            '--note', '平地；更换轮胎'])
            port = mock.Mock(port='COM11')
            def fake_record(port, raw, csv_file, quality, **kwargs):
                self.assertEqual(kwargs['progress_interval'], 0)
                self.assertTrue(callable(kwargs['on_progress']))
                quality.write(json.dumps({'normal_end': True, 'complete_without_loss': True, 'received_samples': 100}))
            with mock.patch('record_identification.record', side_effect=fake_record), mock.patch.object(bike.threading, 'Thread'), mock.patch('sys.stdout', new=io.StringIO()):
                bike.capture(port, config, args)
            info = json.loads(next(Path(folder).glob('*.run.json')).read_text(encoding='utf-8'))
            self.assertEqual(info['note'], '平地；更换轮胎')
            self.assertEqual(info['port'], 'COM11')

    def test_profile22_selection(self):
        args=bike.parser().parse_args(['record','--name','C_p22','--profile','22'])
        self.assertEqual(args.profile,22)
        with self.assertRaises(SystemExit), mock.patch('sys.stderr',new=io.StringIO()):
            bike.parser().parse_args(['record','--profile','23'])

    def test_default_port_and_modes(self):
        args = bike.parser().parse_args(['show'])
        self.assertEqual(args.port, 'COM11')
        self.assertEqual(bike.parser().parse_args(['--port', 'COM7', 'show']).port, 'COM7')
        changes = bike.assignments(['K=101', 'Rlow=12.5', 'mode=shadow'])
        self.assertEqual(changes['filter.rate.mode'], 2)
        self.assertEqual(changes['dynamic.mode'], 1)
        for items in (['K=nan'], ['K=1', 'dynamic.k=2'], ['oops=1'],
                      ['K=1\nparam apply'], ['mode=on', 'filter=off']):
            with self.assertRaises(ValueError):
                bike.assignments(items)

    def test_apply_backup_and_readback(self):
        port = Port()
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            after = bike.apply_changes(console, before, {'dynamic.k': 101}, folder, lambda _: None)
            self.assertEqual(after.values['dynamic.k'], 101)
            files = list(Path(folder).rglob('*.json'))
            self.assertEqual(len(files), 2)
            backup = next(f for f in files if '_before_' in f.name)
            self.assertEqual(bike.load_config(backup).bits, before.bits)
        self.assertEqual(port.sent, ['param show', 'param begin', 'param set dynamic.k 101',
                                     'param validate', 'param apply', 'param show'])

    def test_rejected_edit_cancels_only_own_draft(self):
        port = Port()
        port.reject = 'param validate'
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ValueError, 'TEST_REJECT'):
                bike.apply_changes(console, before, {'dynamic.k': 101}, folder, lambda _: None)
        self.assertEqual(port.sent[-1], 'param cancel')
        self.assertNotIn('param apply', port.sent)
        self.assertEqual(port.values['dynamic.k'], 100)

    def test_apply_failure_keeps_draft_no_retry(self):
        port = Port()
        port.reject = 'param apply'
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                bike.apply_changes(console, before, {'dynamic.k': 101}, folder, lambda _: None)
        self.assertEqual(port.sent.count('param apply'), 1)
        self.assertNotIn('param cancel', port.sent)
        self.assertIsNotNone(port.draft)

    def test_existing_draft_and_revision_conflict(self):
        for draft in (True, False):
            port = Port()
            port.draft = port.values.copy() if draft else None
            port.revision_conflict = not draft
            console = bike.Console(port)
            before = console.snapshot()
            with tempfile.TemporaryDirectory() as folder:
                with self.assertRaises(ValueError):
                    bike.apply_changes(console, before, {'dynamic.k': 101}, folder, lambda _: None)
            self.assertNotIn('param apply', port.sent)
            self.assertEqual('param cancel' in port.sent, not draft)

    def test_noop_does_not_write(self):
        port = Port()
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            bike.apply_changes(console, before, {'dynamic.k': 100}, folder, lambda _: None)
            self.assertEqual(list(Path(folder).iterdir()), [])
        self.assertEqual(port.sent, ['param show'])

    def test_float32_equivalent_is_noop(self):
        port=Port();port.values['dynamic.w']=0.0036414
        console=bike.Console(port);before=console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            bike.apply_changes(console,before,{'dynamic.w':0.0036414},folder,lambda _:None)
        self.assertEqual(port.sent,['param show'])

    def test_corrupt_readback_retries_read_only(self):
        class CorruptPort(Port):
            corrupt_remaining=1
            def write(self,wire):
                super().write(wire)
                if b'param show' in wire and self.revision>3 and self.corrupt_remaining:
                    self.corrupt_remaining-=1
                    self.pending=self.pending.replace(b'bits=42ca0000',b'bits=42ca0000 x',1)
        for count in (1,3):
            port=CorruptPort();port.corrupt_remaining=count
            console=bike.Console(port);before=console.snapshot()
            with tempfile.TemporaryDirectory() as folder:
                if count==1:
                    result=bike.apply_changes(console,before,{'dynamic.k':101},folder,lambda _:None)
                    self.assertEqual(result.values['dynamic.k'],101)
                else:
                    with self.assertRaisesRegex(ValueError,'连续3次'):
                        bike.apply_changes(console,before,{'dynamic.k':101},folder,lambda _:None)
                    diag=next(Path(folder).rglob('*readback_error*.json'))
                    self.assertEqual(len(json.loads(diag.read_text())['attempts']),3)
                self.assertEqual(port.sent.count('param apply'),1)
                self.assertNotIn('param cancel',port.sent)

    def test_unrequested_change_rejected(self):
        port = Port()
        port.tamper = True
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ValueError, '未请求修改'):
                bike.apply_changes(console, before, {'dynamic.k': 101}, folder, lambda _: None)

    def test_export_no_overwrite_and_tamper(self):
        config = bike.Console(Port()).snapshot()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'backup.json'
            bike.export_config(path, config)
            with self.assertRaises(FileExistsError):
                bike.export_config(path, config)
            data = json.loads(path.read_text(encoding='utf-8'))
            data['metadata'] = [s for s in data['metadata'] if not s.startswith('# cfg dynamic.k=')]
            path.write_text(json.dumps(data), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, '缺字段'):
                bike.load_config(path)

    def test_restore_complete_configuration(self):
        port = Port()
        console = bike.Console(port)
        before = console.snapshot()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'backup.json'
            bike.export_config(path, before)
            current = bike.apply_changes(console, before, {'dynamic.k': 105}, folder, lambda _: None)
            restored = bike.apply_changes(console, current, bike.load_config(path).values, folder, lambda _: None)
        self.assertEqual(restored.bits, before.bits)

    def test_recorder_checks_expected_configuration_before_injection(self):
        # Real C-generated schema5 transport, including frozen metadata and END.
        from record_identification import record
        from debug_binary import CaptureDecoder
        source = Path('build/refactor_variable_2.bin')
        if not source.exists():
            self.skipTest('Run tests/run_refactor_tests.py for C-generated fixture')
        raw = source.read_bytes()
        decoder = CaptureDecoder(io.BytesIO())
        decoder.feed(raw)
        expected = decoder.config
        for match in (True, False):
            if not match:
                expected.bits['dynamic.k'] ^= 1
            class Stream:
                def __init__(self):
                    self.data = b'# R id=9000 result=ok\r\n' + raw
                    self.sent = []
                def write(self, data):
                    self.sent.append(data)
                def read(self, _):
                    data, self.data = self.data[:137], self.data[137:]
                    return data
            stream = Stream()
            now = 0
            actions = queue.Queue()
            def clock():
                nonlocal now
                now += .001
                return now
            def announce(message):
                if message.startswith('Recording ready:'):
                    actions.put('s')
            quality = io.StringIO()
            def run():
                record(stream, io.BytesIO(), io.BytesIO(), quality, profile=21,
                       actions=actions, clock=clock, announce=announce, expected_config=expected)
            if match:
                run()
                self.assertTrue(json.loads(quality.getvalue())['complete_without_loss'])
            else:
                with self.assertRaisesRegex(ValueError, 'matching expected configuration'):
                    run()
                self.assertNotIn(b'@9003 ident start\n', stream.sent)


if __name__ == '__main__':
    unittest.main()
