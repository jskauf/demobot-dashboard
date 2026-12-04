import unittest
from voice_listener import FOLLOW, GO, WAKE, WakeGate

def speech(phrase,scores=None):
    tokens=phrase.split()
    return {'text':phrase,'result':[{'word':w,'conf':c,'start':.2*i,'end':.2*i+.18}
            for i,(w,c) in enumerate(zip(tokens,scores or [.99]*len(tokens)))]}

class SingleDecoderTest(unittest.TestCase):
    def setUp(self):
        self.gate=WakeGate()
    def actions(self,phrase,now,scores=None):
        return [x['event'] for x in self.gate.final(speech(phrase,scores),now) if x['event'] in ('wake','command')]
    def test_live_wakes(self):
        for scores in ([1.,.58,1.],[1.,.862,1.],[1.,1.,1.]):
            self.assertEqual(self.actions(WAKE,1.,scores),['wake'])
    def test_two_utterances_and_one_shot(self):
        self.assertEqual(self.actions(FOLLOW,1.),[])
        self.assertEqual(self.actions(WAKE,2.),['wake'])
        self.assertEqual(self.actions(FOLLOW,4.),['command'])
        self.assertEqual(self.actions(GO,4.5),[])
        self.assertEqual(self.actions(WAKE+' '+GO,5.),[])
    def test_negation_unclear_and_expiration(self):
        for neg in ['do not '+GO,"don't "+FOLLOW,'follow way points tomorrow','[unk] '+GO]:
            self.actions(WAKE,1.)
            self.assertEqual(self.actions(neg,2.),[])
            self.assertEqual(self.actions(FOLLOW,3.),[])
        self.actions(WAKE,0.)
        self.assertEqual(self.actions(GO,5.),[])
        self.actions(WAKE,1.)
        self.assertEqual(self.actions(FOLLOW,2.,[1.,.69,1.]),[])
    def test_exact_wake_survives_imperfect_word_alignment(self):
        candidate = speech(WAKE, [1., .721, 1.])
        candidate['result'][1]['end'] = candidate['result'][1]['start']
        events = self.gate.final(candidate, 3.)
        self.assertIn('wake', [event['event'] for event in events])
        self.assertNotIn('command', [event['event'] for event in events])

    def test_exact_wake_without_optional_word_metadata(self):
        events = self.gate.final({'text': WAKE}, 3.)
        self.assertIn('wake', [event['event'] for event in events])

    def test_timestamp(self):
        wake=next(e for e in self.gate.final(speech(WAKE),4.254) if e['event']=='wake')
        self.assertEqual(wake['monotonic_ms'],4254)

if __name__=='__main__':unittest.main()
