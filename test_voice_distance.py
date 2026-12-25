"""Offline voice grammar checks. No microphone, route or drive needed."""
import json
import unittest
from unittest.mock import Mock

from voice_listener import GRAMMAR, WAKE, SpeechDecoder, WakeGate


def speech(phrase):
    words = [{'word': word, 'conf': .98, 'start': i*.24, 'end': i*.24+.21}
             for i, word in enumerate(phrase.split())]
    return {'text': phrase, 'result': words}


def actions(events):
    return [e for e in events if e['event'] in ('wake','command')]


class DistanceCommands(unittest.TestCase):
    def test_spoken_grammar_and_one_shot_wake(self):
        numbers = 'one two three four five six seven eight nine ten'.split()
        for n, word in enumerate(numbers, 1):
            distance = word + (' foot' if n == 1 else ' feet')
            for direction in ('forward','backward','left','right'):
                for order in (direction+' '+distance, distance+' '+direction):
                    for prefix in ('', 'go ', 'move '):
                        phrase = prefix+order
                        expected = f'move {n} {direction}'
                        with self.subTest(phrase=phrase):
                            self.assertIn(phrase, GRAMMAR)
                            self.assertIn(WAKE+' '+phrase, GRAMMAR)
                            gate = WakeGate()
                            self.assertFalse(actions(gate.final(speech(phrase), 1)))
                            inline = actions(gate.final(speech(WAKE+' '+phrase), 2))
                            self.assertEqual(inline, [
                                {'event':'wake','inline':True,'monotonic_ms':2000},
                                {'event':'command','command':expected,'monotonic_ms':2000}])
                            self.assertFalse(actions(gate.final(speech(phrase), 3)))
                            gate.final(speech(WAKE), 4)
                            split = actions(gate.final(speech(phrase), 5))
                            self.assertEqual(split, [
                                {'event':'command','command':expected,'monotonic_ms':5000}])
                            self.assertFalse(actions(gate.final(speech(phrase), 6)))

    def test_exact_numeric_tokens(self):
        for text, expected in [('Hey BotBox, forward 2 feet','move 2 forward'),
                               ('Hey BotBox, go 1 foot left','move 1 left'),
                               ('hey bot box move 10 feet backward','move 10 backward')]:
            self.assertEqual(actions(WakeGate().final(speech(text), 1))[-1]['command'], expected)

    def test_reject_invalid_phrases_and_consume_previous_wake(self):
        for invalid in ('forward','go forward','two feet','forward two','go two forward',
                        'forward 0 feet','zero feet right','eleven feet left','left 11 feet',
                        'left -1 foot','left 01 foot','left 1.5 feet','minus two feet right',
                        'go two point five feet backward','two foot forward','one feet right',
                        'go to feet left','two meters backward','two feet left right',
                        'turn left two feet','forward two feet later','do not move two feet left',
                        "don't go right two feet",'never move right two feet','[unk] left two feet',
                        'go to way point two feet','spin around two feet','cancel two feet right',
                        'two feet left then spin around','go forward two feet stop'):
            with self.subTest(invalid=invalid):
                gate = WakeGate()
                self.assertFalse(actions(gate.final(speech(WAKE+' '+invalid), 1)))
                gate.final(speech(WAKE), 2)
                self.assertFalse(actions(gate.final(speech(invalid), 3)))
                self.assertFalse(actions(gate.final(speech('spin around'), 4)))

    def test_wake_expiration_and_other_actions(self):
        gate = WakeGate()
        self.assertFalse(actions(gate.final(speech('hey box left one foot'), 1)))
        gate.final(speech(WAKE), 2)
        self.assertFalse(actions(gate.final(speech('go left one foot'), 7)))
        self.assertFalse(actions(gate.final(speech(WAKE+' go to way point'), 8)))
        for command, expected in [('follow way points','go_to_waypoint'),
                                  ('spin around','spin_around'),('cancel','cancel')]:
            gate.final(speech(WAKE), 9)
            self.assertEqual(actions(gate.final(speech(command),10))[0]['command'], expected)
            self.assertFalse(actions(gate.final(speech('go two feet left'),11)))
        for phrase in ('stop','cancel','stop spinning',WAKE+' stop',WAKE+' cancel'):
            self.assertIn(phrase,GRAMMAR)
            events = gate.final(speech(phrase),12)
            self.assertFalse(actions(events))
            self.assertTrue(any(e.get('text') == phrase for e in events if e['event']=='heard'))

    def test_confidence_word_alignment_and_no_partial_decoding(self):
        phrase = WAKE+' backward two feet'
        for index in range(len(phrase.split())):
            candidate = speech(phrase)
            candidate['result'][index]['conf'] = .5
            self.assertFalse(actions(WakeGate().final(candidate, 1)))
        for bad in ('forward two feet','backward ten feet','backward two',''):
            candidate = speech(WAKE+' '+bad)
            candidate['text'] = phrase
            self.assertFalse(actions(WakeGate().final(candidate, 1)))
        self.assertFalse(actions(WakeGate().final({'text':phrase}, 1)))
        decoder = SpeechDecoder.__new__(SpeechDecoder)
        decoder.gate = WakeGate()
        decoder.phrases = Mock()
        decoder.phrases.AcceptWaveform.side_effect = [False, True]
        decoder.phrases.Result.return_value = json.dumps(speech(phrase))
        self.assertFalse(decoder.feed(b'partial', 1))
        decoder.phrases.Result.assert_not_called()
        self.assertEqual(actions(decoder.feed(b'final',2))[-1]['command'], 'move 2 backward')


if __name__ == '__main__':
    unittest.main()
