"""Explicit rear commands interleaved with a real C-produced capture stream."""
import io
import json
from pathlib import Path
import queue
import struct
import sys
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from record_identification import record, parse_rear_command


def units(raw):
    result=[]
    while raw:
        size={b'NDB1':100,b'NDB2':128,b'NDB3':164,b'NDX1':64}.get(raw[:4])
        if size is None: size=raw.index(b'\n')+1
        result.append(raw[:size]);raw=raw[size:]
    return result


class Port:
    def __init__(self, reply_result='ok', delay=0, drop=False, diag_parts=3):
        packets=units((ROOT/'build/moving_normal.bin').read_bytes())
        first_sample=next(i for i,p in enumerate(packets) if p[:4]==b'NDB3' and p[5]&63==2)
        self.first=packets[:first_sample+1];self.rest=packets[first_sample+1:]
        self.commands=[];self.chunks=[];self.seq=0;self.finished=False
        self.reply_result=reply_result;self.delay=delay;self.drop=drop;self.wait=0
        self.diag_parts=diag_parts

    def encode(self, packets):
        out=[]
        for p in packets:
            if p[:4] in (b'NDB1',b'NDB2',b'NDB3',b'NDX1'):
                p=bytearray(p);struct.pack_into('<I',p,8,self.seq);self.seq+=1
                struct.pack_into('<I',p,len(p)-4,zlib.crc32(p[:-4]))
            out.append(bytes(p))
        return b''.join(out)

    def write(self, wire):
        self.commands.append(wire)
        request,command=wire.decode().strip().split(' ',1)
        if command=='ident configure 1':self.chunks.append(b'# R id=9000 result=ok\r\n')
        elif command=='ident record moving':self.chunks.append(self.encode(self.first))
        elif command.startswith('rear '):
            self.wait=self.delay
            if self.drop:return
            fields='accepted=1' if self.reply_result=='ok' else 'code=REAR_BUSY'
            text=f'# R id={request[1:]} result={self.reply_result} rear=1 {fields}\r\n'.encode()
            if command=='rear diag' and self.reply_result=='ok':
                text=b''.join(f'# R id={request[1:]} result=ok rear=1 {part}\r\n'.encode()
                    for part in ['stop_valid=1 stop=OTHER peer_status=0x0208',
                                 'foc_fault=2 current_status=0x0208',
                                 'first_rpm_cmd_x10=200 control_mode=FOC_SPEED'][:self.diag_parts])
            packets=[]
            for line in text.splitlines(keepends=True):
                for start in range(0,len(line),84):
                    payload=line[start:start+84]
                    flags=4|(128 if start==0 else 0)|(64 if start+84>=len(line) else 0)
                    p=b'NDB1'+struct.pack('<BBHI',1,flags,len(payload),0)+payload.ljust(84,b'\0')+b'\0'*4
                    packets.append(p)
            reply=self.encode(packets)
            self.chunks.extend(reply[i:i+17] for i in range(0,len(reply),17))

    def read(self, _):
        if self.wait:self.wait-=1;return b''
        if self.chunks:return self.chunks.pop(0)
        if not self.finished:
            self.finished=True;return self.encode(self.rest)
        return b''


class MovingCommandsTests(unittest.TestCase):
    def run_capture(self, after_ready, before=(), on_progress=None, progress_interval=5, ground_stop=None,
                    stop_at_turns=None, **port_options):
        p=Port(**port_options);actions=queue.Queue()
        for action in before:actions.put(action)
        messages=[];now=0.0
        def clock():
            nonlocal now
            now+=.025
            return now
        def announce(message):
            messages.append(message)
            if message.startswith('Recording ready:'):
                for action in after_ready:actions.put(action)
        files=[io.BytesIO() for _ in range(5)];quality=io.StringIO();log=io.StringIO()
        record(p,files[0],files[1],quality,profile=1,actions=actions,baseline=True,
               moving=True,motion_file=files[2],slow_file=files[3],event_file=files[4],
               rear_commands_file=log,clock=clock,announce=announce,seconds=60,
               on_progress=on_progress,progress_interval=progress_interval,ground_stop=ground_stop,
               stop_at_turns=stop_at_turns)
        return p,json.loads(quality.getvalue()),[json.loads(x) for x in log.getvalue().splitlines()],messages

    def test_ground_is_operator_triggered_once_even_if_ack_is_lost(self):
        p, _, _, _ = self.run_capture(['g', 'g', 'rear speed 60'], before=['g'],
                                       ground_stop=(-20, 1000), drop=True)
        self.assertEqual([s for s in p.commands if b'rear ' in s], [b'@10001 rear ground -20 1000\n'])

    def test_ground_distance_wire_command(self):
        p, _, _, _ = self.run_capture(['g', 'g'], ground_stop=(80, 5000), stop_at_turns=4.25)
        self.assertEqual([s for s in p.commands if b'rear ground' in s], [b'@10001 rear ground 80 5000 4.25\n'])

    def test_local_status_help_preserve_data_and_send_no_commands(self):
        snapshots = []
        def progress(snapshot):
            snapshots.append(snapshot)
            # Presentation clients cannot accidentally modify decoder state.
            if snapshot['sample']:
                snapshot['sample']['wheel_rpm'] = 999999
        baseline, original, _, _ = self.run_capture([])
        port, quality, _, messages = self.run_capture(['status', 'h'], on_progress=progress, progress_interval=0)
        self.assertEqual(port.commands, baseline.commands)
        self.assertEqual(quality, original)
        self.assertEqual(len(snapshots), 1)  # Only the explicit status command.
        self.assertTrue(any(s['stage'] == 'recording' for s in snapshots))
        self.assertTrue(any('后轮' in m and 'status' in m for m in messages))

    def test_progress_marks_age_while_waiting_for_new_samples(self):
        snapshots = []
        _, quality, _, _ = self.run_capture(['rear status'], delay=50,
            on_progress=snapshots.append, progress_interval=.1)
        self.assertTrue(any((s['sample_age_s'] or 0) > 1 for s in snapshots))
        self.assertEqual(quality['received_samples'], 1000)

    def test_explicit_sequence_ack_and_marker_ids_without_losing_samples(self):
        p,q,log,msg=self.run_capture(['rear speed 20','m first','rear speed 30','rear speed 20','rear status','rear stop'])
        self.assertEqual([x for x in p.commands if b'rear ' in x],
            [b'@10001 rear speed 20\n',b'@10003 rear speed 30\n',b'@10004 rear speed 20\n',b'@10005 rear status\n',b'@10006 rear stop\n'])
        self.assertIn(b'@10002 capture mark 1\n',p.commands)
        self.assertEqual(q['received_samples'],1000)
        self.assertTrue(q['complete_without_loss'])
        self.assertEqual([r['state'] for r in q['rear_commands']],['acknowledged']*5)
        self.assertEqual(sum(r['event']=='reply' for r in log),5)
        self.assertTrue(any('Rear request accepted' in x for x in msg))

    def test_startup_and_draining_do_not_queue_speed_but_stop_remains_available(self):
        p,q,_,msg=self.run_capture(['q','rear speed 30','rear stop'],before=['rear speed 20'])
        self.assertEqual([x for x in p.commands if b'rear ' in x],[b'@10001 rear stop\n'])
        self.assertTrue(any('not sent' in x for x in msg))
        self.assertTrue(q['normal_end'])

    def test_q_alone_does_not_stop_motor(self):
        p,_,_,_=self.run_capture(['q'])
        self.assertFalse(any(b'rear ' in x for x in p.commands))

    def test_diag_keeps_all_three_fragmented_reply_lines(self):
        p,q,log,_=self.run_capture(['rear diag'])
        self.assertIn(b'@10001 rear diag\n',p.commands)
        entry=q['rear_commands'][0]
        self.assertEqual(entry['state'],'acknowledged')
        self.assertEqual(len(entry['replies']),3)
        self.assertIn('peer_status=0x0208',entry['replies'][0])
        self.assertEqual(sum(r['event']=='reply' for r in log),3)

    def test_partial_diag_is_not_marked_complete(self):
        _,q,_,_=self.run_capture(['rear diag'],diag_parts=2)
        self.assertEqual(q['rear_commands'][0]['state'],'unconfirmed')
        self.assertEqual(len(q['rear_commands'][0]['replies']),2)

    def test_board_rejection_logged_without_retry(self):
        p,q,log,msg=self.run_capture(['rear speed 30'],reply_result='error')
        self.assertEqual(q['rear_commands'][0]['state'],'rejected')
        self.assertEqual(sum(b'rear speed' in x for x in p.commands),1)
        self.assertTrue(any('REAR_BUSY' in x for x in msg))

    def test_missing_ack_is_unconfirmed_never_retried(self):
        p,q,log,msg=self.run_capture(['rear speed 30'],delay=90,drop=True)
        self.assertEqual(q['rear_commands'][0]['state'],'unconfirmed')
        self.assertTrue(any(x['event']=='timeout' for x in log))
        self.assertEqual(sum(b'rear speed' in x for x in p.commands),1)
        self.assertTrue(q['complete_without_loss'])

    def test_late_reply_resolves_unconfirmed_request(self):
        _,q,log,_=self.run_capture(['rear speed 30'],delay=90)
        self.assertTrue(any(x['event']=='timeout' for x in log))
        self.assertEqual(q['rear_commands'][0]['state'],'acknowledged')

    def test_end_without_reply_is_not_success(self):
        _,q,log,_=self.run_capture(['rear speed 30'],drop=True)
        self.assertEqual(q['rear_commands'][0]['state'],'unconfirmed')
        self.assertTrue(any(x['event']=='capture_ended_without_reply' for x in log))

    def test_explicit_stop_is_available_before_readiness(self):
        p,_,_,_=self.run_capture([],before=['rear stop'],drop=True)
        self.assertIn(b'@10001 rear stop\n',p.commands)

    def test_only_supported_finite_commands_are_accepted(self):
        for text in ['rear speed nan','rear speed inf','rear speed 1e999','rear speed 30 0',
                     'rear speed 30 600001','rear speed 30\nbalance start','rear init','rear torque 1']:
            with self.subTest(text=text),self.assertRaises(ValueError):parse_rear_command(text)
        self.assertEqual(parse_rear_command('REAR SPEED -20.5 40000'),'rear speed -20.5 40000')
        self.assertEqual(parse_rear_command('rear speed 0'),'rear speed 0')
        self.assertEqual(parse_rear_command('rear speed'),'rear speed')
        p,q,_,_=self.run_capture(['rear speed nan','rear init','rear speed 30 0'])
        self.assertFalse(any(b'rear ' in x for x in p.commands))
        self.assertTrue(q['complete_without_loss'])


if __name__=='__main__':unittest.main()
