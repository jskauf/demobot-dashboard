"""No microphone, drive, services or ROS needed."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import Mock

from voice_detection import VoicePipeline, SpeechEnd, STOP_WORDS
from voice_listener import WakeGate, WAKE, read_levels, listener_options, RESPEAKER
from voice_service import Session, VoiceService
from voice_diagnostics import History
from test_voice_listener import speech


def machine(text='', partial='', stop='', keyword='', complete=False):
    def fake(final='', part=''):
        r = Mock()
        r.AcceptWaveform.return_value = complete
        r.PartialResult.return_value = json.dumps({'partial':part})
        r.FinalResult.return_value = json.dumps(speech(final))
        return r
    d = VoicePipeline.__new__(VoicePipeline)
    d.commands, d.keyword, d.interrupt = fake(text,partial), fake(keyword), fake('',stop)
    d.decoders = (d.commands, d.keyword, d.interrupt)
    d.gate = WakeGate()
    d.reset()
    return d


def service():
    api = VoiceService(Path('.'),threading.RLock(),Mock(proc=None),Mock(),Mock(),Mock(),
                       lambda:(1,False),clock=lambda:10.)
    api.session = Session(('abcdefgh','abc'),'test',None,0,'',None,None,confirmed=True)
    api.make_wiggle = Mock()
    return api, api.session


class Audio(unittest.TestCase):
    def test_six_channel_processed_input_only(self):
        from struct import pack
        x = pack('<6h',120,21000,22000,23000,24000,25000)*320
        left,right,*_ = read_levels(x,6)
        self.assertEqual(set(left),{120})
        self.assertEqual(left,right)
        opts=listener_options(['--model','demo'])
        self.assertEqual((opts.device,opts.rate,opts.channels),RESPEAKER)

    def test_room_floor_and_silence_tail(self):
        for floor in (-84.,-49.,-30.):
            end=SpeechEnd()
            for i in range(80):
                db = -12. if 40<=i<60 else floor
                self.assertEqual(end.feed(db,i*.02),i>=74)
            self.assertLessEqual(end.floor, floor+.001)

    def test_no_cut_after_number_or_wake(self):
        for text in (WAKE, WAKE+' two feet', 'do not', WAKE+' never'):
            d=machine(text,partial=text,keyword=WAKE)
            for i in range(45):
                self.assertFalse(d.feed(b'',i*.02,-15 if 8<=i<20 else -60))
            d.commands.FinalResult.assert_not_called()

    def test_stable_stop_is_early_and_vetoes_later_motion(self):
        d=machine(WAKE+' spin around',stop='stop',keyword=WAKE)
        self.assertFalse(d.feed(b'',1.,-13))
        self.assertEqual(d.feed(b'',1.08,-18)[0]['event'],'interrupt')
        d.commands.AcceptWaveform.return_value=True
        events=d.feed(b'',1.10,-40)
        self.assertFalse(any(x['event'] in ('wake','command','interrupt') for x in events))
        self.assertIsNone(d.gate.deadline)

    def test_stop_cannot_be_overridden_even_by_complete_move(self):
        d=machine(WAKE+' two feet right',complete=True)
        d.interrupt.FinalResult.return_value=json.dumps(speech('stop'))
        self.assertEqual([e['event'] for e in d.feed(b'',1.,-15)],
                         ['interrupt','recognition','heard'])

    def test_wake_requires_both_detectors_and_no_partial_drive(self):
        for keyword,phrase,ok in [(WAKE,WAKE,True),('',WAKE,False),(WAKE,'hey hot box',False)]:
            d=machine(phrase,keyword=keyword,complete=True)
            events=d.feed(b'',1.,-15)
            self.assertEqual(any(e['event']=='wake' for e in events),ok)
            self.assertFalse(any(e['event']=='command' for e in events))
        d=machine(WAKE,keyword=WAKE,complete=True)
        d.commands.FinalResult.return_value=json.dumps(speech(WAKE,[.2,.2,.3]))
        self.assertFalse(any(e['event']=='wake' for e in d.feed(b'',1.,-15)))

    def test_audio_gap_resets_all_decoders(self):
        d=machine('spin around',complete=True)
        d.gate.deadline = 6.
        d.reset()
        self.assertFalse(any(e['event']=='command' for e in d.feed(b'',1.,-18)))
        for model in d.decoders:
            self.assertEqual(model.Reset.call_count,2)

    def test_persistent_history_is_bounded_without_speech_or_credentials(self):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)
            for _ in range(2):
                h=History(path)
                h.LIMIT=180
                for i in range(6):
                    h.add(dict(event='recognition',candidate='private words',heard='secret',
                               pin='1234',accepted=True,endpointMs=300))
                h.close()
            files=list(path.iterdir())
            self.assertEqual(len(files),2)
            for p in files:
                self.assertEqual(p.stat().st_mode & 0o777,0o600)
                for line in p.read_text().splitlines():
                    self.assertEqual(set(json.loads(line)),{'timeMs','event','accepted','endpointMs'})


class Dispatch(unittest.TestCase):
    def test_stop_variants_for_active_spin_or_voice_route(self):
        for text in STOP_WORDS:
            for kind in ('spin','move_proc','spoken_route'):
                api,s=service()
                obj=Mock()
                setattr(s,kind,obj)
                if kind!='spin':
                    api.routes.proc=obj
                    api.routes.operator_stop.return_value=(200,{})
                api.handle(s,dict(event='heard',text=text))
                if kind=='spin':
                    obj.cancel.assert_called_once()
                else:
                    api.routes.operator_stop.assert_called_once_with(api.motor)
                self.assertIsNone(s.wake_ms)
                api.send.assert_not_called()

    def test_stop_does_not_control_an_unrelated_route(self):
        api,s=service()
        api.routes.proc=Mock()
        api.handle(s,dict(event='interrupt',text='stop'))
        api.routes.operator_stop.assert_not_called()
        api.motor.assert_not_called()

    def test_rejected_phrase_clears_dashboard_and_permission(self):
        for ev in [dict(event='heard',text='unclear',accepted=False,reason='Unclear distance command'),
                   dict(event='timeout'),dict(event='audio_gap')]:
            api,s=service()
            api.handle(s,dict(event='wake',monotonic_ms=10000,inline=True))
            self.assertEqual(api.state['state'],'awake')
            api.handle(s,ev)
            self.assertEqual(api.state['state'],'listening')
            self.assertFalse(s.authorized_wake)
            self.assertIsNone(s.wake_ms)
            api.handle(s,dict(event='command',command='spin_around',monotonic_ms=10000))
            api.motor.assert_not_called()

    def test_stop_while_acknowledging_and_late_worker(self):
        api,s=service()
        started,stop=threading.Event(),threading.Event()
        task=api.make_wiggle.return_value
        task.run.side_effect=lambda:(started.set(),stop.wait(1.),'late')[-1]
        task.cancel.side_effect=stop.set
        api.handle(s,dict(event='wake',monotonic_ms=10000),background=True)
        self.assertTrue(started.wait(.4))
        api.handle(s,dict(event='interrupt',text='stop'))
        self.assertTrue(stop.is_set())
        self.assertEqual(api.state['lastEvent'],'cancel')
        self.assertIsNone(s.wiggle)
        api.handle(s,dict(event='wake',monotonic_ms=10000,inline=True))
        self.assertIsNone(s.wake_ms)

    def test_independent_expiry_when_no_new_audio(self):
        api,s=service()
        api.handle(s,dict(event='wake',monotonic_ms=10000,inline=True))
        api.clock=lambda:15.
        api.armed_credentials=(s.key[0],s.pin)
        api.watch(dict(armed=True,level=0,online=True))
        self.assertIsNone(s.wake_ms)
        self.assertEqual(api.state['state'],'listening')
