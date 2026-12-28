"""Offline speech processing. Only a complete command may request motion."""
from collections import deque
import json
import math

from voice_listener import WAKE, GRAMMAR, MOVES, COMMANDS, WakeGate, normalized, confident_words, read_levels

# Keep these vocabularies small and independent of the distance grammar.
# Include confusable words so every sound isn't forced into a keyword.
WAKE_WORDS = [WAKE, 'hey hot box', 'hey bob box', 'hey boot box', 'hey robot',
              'hey bobby', 'hey box', 'hey fox', 'hey mailbox', 'hey black box',
              'hey bud box', 'hey bot rocks', 'hey', 'box', '[unk]']
STOP_WORDS = frozenset(prefix + phrase for prefix in ('', WAKE+' ')
                       for phrase in ('stop', 'cancel', 'stop moving', 'stop spinning'))
STOP_GRAMMAR = [*sorted(STOP_WORDS), 'spin around', 'hey bot box spin around',
                'go', 'left', 'right', 'forward', 'backward', 'feet', 'foot',
                'move', 'way point', 'follow way points', WAKE, '[unk]']


class SpeechEnd:
    """Use the processed microphone signal to shorten an unambiguous quiet tail."""
    def __init__(self):
        self.levels = deque(maxlen=100)
        self.restart()

    def restart(self):
        self.last = self.first = None
        self.voiced = self.frames = 0

    def feed(self, db, now):
        self.levels.append(db)
        # A low percentile follows the room floor, without allowing ongoing
        # speech to push the threshold above conversational levels.
        if self.frames % 5 == 0:
            self.floor = min(-24., sorted(self.levels)[len(self.levels)//8])
        self.frames += 1
        if db > max(-61., self.floor+6):
            self.last = now
            if self.first is None:
                self.first = now
            self.voiced += 1
        return (self.voiced >= 5 and now-self.last >= .30)


class VoicePipeline:
    """Parallel vocabularies share one acoustic model and the same PCM timeline."""
    def __init__(self, model_path, rate):
        from vosk import KaldiRecognizer, Model, SetLogLevel
        SetLogLevel(-1)
        model = Model(str(model_path))
        def decoder(words):
            r = KaldiRecognizer(model, rate, json.dumps(words))
            r.SetWords(True)
            return r
        self.commands = decoder(GRAMMAR)
        self.keyword = decoder(WAKE_WORDS)
        self.interrupt = decoder(STOP_GRAMMAR)
        self.gate = WakeGate()
        self.decoders = (self.interrupt, self.keyword, self.commands)
        self.end = SpeechEnd()
        self.restart()

    def restart(self):
        self.end.restart()
        self.stop_sent = False
        self.stop_since = None
        self.wake_seen = False
        self.early = False
        self.next_partial = -math.inf

    def reset(self):
        self.gate.deadline = None
        for r in self.decoders:
            r.Reset()
        self.end = SpeechEnd()
        self.restart()

    def stop(self, txt, now):
        # A partial may only revoke permission. It cannot wake or execute.
        self.gate.deadline = None
        self.stop_sent = True
        return dict(event='interrupt', text=txt, monotonic_ms=round(1000*now))

    def feed(self, audio, now, db=None):
        if db is None:
            db = read_levels(audio, 1)[2]
        quiet = self.end.feed(db, now)
        events = self.gate.expire(now)
        self.interrupt.AcceptWaveform(audio)
        if not self.stop_sent and now >= self.next_partial:
            stop = normalized(json.loads(self.interrupt.PartialResult()).get('partial',''))
            if stop in STOP_WORDS and 'stop' in stop.split():
                if self.stop_since is None:
                    self.stop_since = now
                elif now - self.stop_since >= .04:
                    self.early = True
                    events.append(self.stop(stop, now))
            else:
                self.stop_since = None
        if not self.wake_seen:
            self.keyword.AcceptWaveform(audio)
            if now >= self.next_partial:
                partial = json.loads(self.keyword.PartialResult()).get('partial','')
                self.wake_seen = normalized(partial) == WAKE
        if now >= self.next_partial:
            self.next_partial = now + .035
        complete = self.commands.AcceptWaveform(audio)
        if not complete and not quiet:
            return events
        if not complete and not self.stop_sent:
            partial = normalized(json.loads(self.commands.PartialResult()).get('partial',''))
            # Keep short pauses within a sentence, especially between the
            # wake word and the command, or after a spoken negation.
            body = partial.removeprefix(WAKE+' ')
            if body not in MOVES and body not in COMMANDS and partial not in STOP_WORDS:
                return events
        # The engine's normal endpoint is still used in sustained noise.
        # FinalResult flushes pending frames and closes this utterance.
        result = json.loads(self.commands.FinalResult())
        keyword = json.loads(self.keyword.FinalResult())
        interrupt = normalized(json.loads(self.interrupt.FinalResult()).get('text',''))
        txt = normalized(result.get('text',''))
        verified = self.wake_seen or normalized(keyword.get('text','')) == WAKE
        delay = None if self.end.last is None else round((now-self.end.last)*1000)
        if not self.stop_sent and (txt in STOP_WORDS or interrupt in STOP_WORDS):
            events.append(self.stop(txt if txt in STOP_WORDS else interrupt, now))
        if self.stop_sent:
            selected = next((e['text'] for e in events if e['event']=='interrupt'), None)
            selected = selected or (txt if txt in STOP_WORDS else interrupt if interrupt in STOP_WORDS else 'stop')
            verdict = 'Stop heard' if 'stop' in selected else 'Cancel heard'
            actions = self.gate.final({'text':selected},now)
            for e in actions:
                if e['event'] in ('recognition','heard'):
                    e.update(accepted=True,reason=verdict,interrupt=True)
        elif txt == WAKE and not (verified and confident_words(result.get('result',[]), WAKE, .45, .75)):
            # A standalone wake can cause a physical acknowledgement. The
            # keyword path alone never supplies missing or misheard words.
            self.gate.deadline = None
            actions = [dict(event='recognition', candidate=txt, heard=txt),
                       dict(event='heard', text=txt)]
            for e in actions:
                e.update(accepted=False,reason='Unclear wake phrase',monotonic_ms=round(now*1000))
        else:
            actions = self.gate.final(result, now)
        for e in actions:
            if e['event']=='recognition':
                body = txt.removeprefix(WAKE+' ')
                category = ('stop' if self.stop_sent else 'wake' if txt == WAKE else
                            'distance' if body in MOVES else COMMANDS.get(body,'other'))
                e.update(endpointMs=delay, keyword=verified, earlyStop=self.early,
                         category=category,
                         endpoint='quiet' if quiet else 'model', noiseDb=round(self.end.floor,1))
        events.extend(actions)
        self.restart()
        return events
