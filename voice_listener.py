"""Read the ReSpeaker USB array and recognize BotBox commands entirely on the Pi."""

import argparse
from array import array
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
import signal
import subprocess
import sys
import threading
import time


# Use ALSA's stable card ID rather than its USB enumeration order. The array
# exposes six native channels. Only the first feeds recognition.
RESPEAKER = ('hw:CARD=ArrayUAC10,DEV=0', 16000, 6)
LEGACY_DASHBOARD = ('plughw:CARD=sndrpigooglevoi,DEV=0', 48000, 2)
AUDIO_HZ = 50
MAX_AUDIO_AGE = .35

WAKE = 'hey bot box'
GO = 'go to way point'
FOLLOW = 'follow way points'
SPIN = 'spin around'
COMMANDS = {GO: 'go_to_waypoint', FOLLOW: 'go_to_waypoint', SPIN: 'spin_around', 'cancel': 'cancel'}
NUMBERS = ('one','two','three','four','five','six','seven','eight','nine','ten')
DIRECTIONS = ('forward','backward','left','right')
DIGITS = {str(i):word for i,word in enumerate(NUMBERS,1)}


def distance_commands():
    """Generate exact, complete utterances for both Vosk and the wake gate."""
    for feet, word in enumerate(NUMBERS, 1):
        distance = word + (' foot' if feet == 1 else ' feet')
        for direction in DIRECTIONS:
            command = f'move {feet} {direction}'
            for prefix in ('', 'go ', 'move '):
                yield f'{prefix}{direction} {distance}', command
                yield f'{prefix}{distance} {direction}', command


MOVES = dict(distance_commands())
GRAMMAR = [WAKE, *COMMANDS, *MOVES, *(WAKE + ' ' + phrase for phrase in (*COMMANDS, *MOVES)),
           # Let the constrained recognizer report likely invalid requests
           # instead of forcing negation, extra words or units into a move.
           'do not move', "don't move", 'never move', 'do not go', "don't go",
           'stop moving', WAKE + ' stop', 'go later', 'move twice',
           'zero feet', 'eleven feet', 'twelve feet', 'thirteen feet', 'fourteen feet',
           'fifteen feet', 'sixteen feet', 'seventeen feet', 'eighteen feet',
           'nineteen feet', 'twenty feet', 'thirty feet', 'forty feet', 'fifty feet',
           'sixty feet', 'seventy feet', 'eighty feet', 'ninety feet', 'one hundred feet',
           'minus two feet', 'two point five feet', 'half a foot', 'one and a half feet',
           'one meter', 'two meters', 'two inches', 'two steps', 'two yards',
           'do not spin around', "don't spin around", 'never spin around', 'spin around later',
           'spin around twice', 'stop spinning', 'turn around', 'look around',
           'do not go to way point', "don't go to way point", 'do not follow way points',
           "don't follow way points", 'never follow way points', 'never go to way point', 'stop',
           'follow way points later', 'follow way points tomorrow', 'go to way point later',
           'go to way point tomorrow', 'follow me to the store', 'go to the store', 'they bought box',
           'hey bob box', 'hey bud box', 'hey box', 'hey boot box', 'hey bot rocks',
           'he bot box', 'hey hot box', 'hey black box', 'hey fox', 'hey robot', 'hey mailbox', '[unk]']


def normalized(text):
    tokens = text.lower().replace('botbox', 'bot box').replace('waypoint', 'way point').split()
    phrase = ' '.join(DIGITS.get(token, token) for token in tokens)
    if phrase.startswith(WAKE + ', '):
        phrase = WAKE + phrase[len(WAKE)+1:]
    return phrase


class WakeGate:
    """One wake enables one command. Only spin and distance can include their wake."""
    def __init__(self, window=5.):
        self.window = window
        self.deadline = None

    def expire(self, now):
        if self.deadline is not None and now >= self.deadline:
            self.deadline = None
            return [{'event': 'timeout'}]
        return []

    def final(self, candidate, now):
        events = self.expire(now)
        phrase = normalized(candidate.get('text', ''))
        words = candidate.get('result', [])
        if not phrase and not words:
            return events
        action = None
        inline = phrase.startswith(WAKE + ' ')
        body = phrase[len(WAKE)+1:] if inline else phrase
        movement = COMMANDS[SPIN] if inline and body == SPIN else MOVES.get(body)
        if phrase == WAKE:
            self.deadline = now + self.window
            action = {'event': 'wake'}
            reason = 'Wake accepted'
        elif movement is not None:
            awake = inline or self.deadline is not None
            self.deadline = None
            if not awake:
                reason = 'Say Hey BotBox first'
            elif confident_words(words, phrase, .75, .89):
                action = {'event': 'command', 'command': movement}
                reason = 'Command accepted'
            else:
                reason = 'Unclear spin command' if body == SPIN else 'Unclear distance command'
        elif phrase in COMMANDS:
            if self.deadline is None:
                reason = 'Say Hey BotBox first'
            elif not confident_words(words, phrase, .75, .89):
                self.deadline = None
                reason = 'Command words were unclear; say Hey BotBox again'
            else:
                self.deadline = None
                action = {'event':'command','command':COMMANDS[phrase]}
                reason = 'Command accepted'
        else:
            self.deadline = None
            reason = ('Pause after Hey BotBox, then say the command' if phrase.startswith(WAKE + ' ')
                      else 'Phrase outside the allowed wake and commands')
        scores = [w.get('conf',0.) for w in words]
        score = round(sum(scores)/len(scores),3) if scores else None
        shown = phrase if '[unk]' not in phrase else 'Speech unclear'
        events.append({'event':'recognition','candidate':phrase[:120],'heard':phrase[:120],
                       'confidence':score,'openConfidence':None,'accepted':action is not None,
                       'openEndpoint':'grammar','reason':reason})
        events.append({'event':'heard','text':shown[:120],'accepted':action is not None,'reason':reason})
        if action:
            if inline:
                events.append({'event': 'wake', 'inline': True})
            events.append(action)
        for event in events:
            event['monotonic_ms'] = round(now*1000)
        return events


def confident_words(words, phrase, minimum, average):
    tokens = [w.get('word') for w in words]
    if not all(isinstance(w, str) and len(w.split()) == 1 for w in tokens):
        return False
    if normalized(' '.join(tokens)) != phrase:
        return False
    scores = [w.get('conf',0.) for w in words]
    try:
        durations = [w['end']-w['start'] for w in words]
        span = words[-1]['end']-words[0]['start']
        return (all(math.isfinite(v) and minimum <= v <= 1. for v in scores)
                and sum(scores)/len(scores) >= average and .20 <= span <= 3.
                and all(.025 <= duration <= 1.2 for duration in durations))
    except (TypeError,KeyError,IndexError):
        return False


def emit(event, now):
    print(json.dumps({**event,'monotonic_ms':round(now*1000)}, allow_nan=False), flush=True)


class SpeechDecoder:
    def __init__(self, model_path, rate):
        from vosk import KaldiRecognizer, Model, SetLogLevel
        SetLogLevel(-1)
        self.phrases = KaldiRecognizer(Model(str(model_path)),rate,json.dumps(GRAMMAR))
        self.phrases.SetWords(True)
        self.gate = WakeGate()

    def reset(self):
        self.phrases.Reset()
        self.gate.deadline = None

    def feed(self, audio, now):
        if self.phrases.AcceptWaveform(audio):
            return self.gate.final(json.loads(self.phrases.Result()),now)
        return self.gate.expire(now)


def read_levels(raw, channels):
    samples = array('h')
    samples.frombytes(raw)
    if sys.byteorder != 'little':
        samples.byteswap()
    left = samples[::channels]
    # Only conventional stereo devices participate in louder-channel selection.
    right = samples[1::2] if channels == 2 else left
    def dbfs(channel):
        energy = sum(value * value for value in channel) / len(channel)
        return max(-96., 10 * math.log10(max(1e-6, energy) / (32768 ** 2)))
    return left, right, dbfs(left), dbfs(right)


def listen(args):
    from voice_diagnostics import VoiceDiagnostics
    with VoiceDiagnostics() as diagnostics:
        capture_audio(args, diagnostics)


def capture_audio(args, diagnostics):
    from voice_detection import VoicePipeline
    def record_gap(reason, now):
        event = {'event':'audio_gap','monotonic_ms':round(now*1000),'reason':reason}
        diagnostics.publish(event)
        emit(event,now)
    if not args.model.is_dir():
        raise ValueError('Offline speech model is missing')
    decoder = VoicePipeline(args.model, args.rate)
    command = ['arecord', '--quiet', '--buffer-time=140000', '--period-time=20000',
               '--device', args.device, '--format', 'S16_LE',
               '--rate', str(args.rate), '--channels', str(args.channels), '--file-type', 'raw']
    capture = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE)
    previous_handler = signal.getsignal(signal.SIGTERM)
    def terminate(_signum, _frame):
        raise SystemExit
    signal.signal(signal.SIGTERM, terminate)
    try:
        frame_bytes = args.channels * 2
        chunk_bytes = (args.rate // AUDIO_HZ) * frame_bytes
        # Single ASR frames can take more than 200 ms on the Pi. Retain enough
        # captured audio to bridge a stall within the allowed freshness window.
        chunks = Queue(maxsize=math.ceil(MAX_AUDIO_AGE * AUDIO_HZ) + 1)
        def read_audio():
            sequence = 0
            while True:
                raw = capture.stdout.read(chunk_bytes)
                packet = (sequence, time.monotonic(), raw)
                try:
                    chunks.put_nowait(packet)
                except Full:
                    # Preserve real time on overload. A sequence gap resets both
                    # decoders, so a phrase cannot span dropped audio.
                    try:
                        chunks.get_nowait()
                    except Empty:
                        pass
                    chunks.put_nowait(packet)
                if len(raw) != chunk_bytes:
                    return
                sequence += 1

        reader = threading.Thread(target=read_audio, name='microphone-capture', daemon=True)
        reader.start()
        expected = 0
        next_level = 0.
        ready = False
        channel = 0
        clipped = peak = 0
        next_signal = 0.
        while True:
            seq, now, raw = chunks.get()
            awake = decoder.gate.deadline is not None
            late = time.monotonic() - now > MAX_AUDIO_AGE
            if seq != expected or late:
                record_gap('capture sequence skipped' if seq != expected else 'stale input frame', now)
                decoder.reset()
                if awake:
                    emit({'event': 'timeout', 'cause': 'audio_gap'}, now)
                awake = False
            expected = seq + 1
            if len(raw) != chunk_bytes:
                if args.device == RESPEAKER[0]:
                    raise RuntimeError('ReSpeaker unavailable. Check the USB connection and microphone access.')
                raise RuntimeError('Microphone capture ended; check the selected ALSA input')
            if late:
                continue
            left, right, l_db, r_db = read_levels(raw, args.channels)
            if not ready:
                emit({'event': 'ready', 'rate': args.rate, 'channels': args.channels, 'device': args.device}, now)
                ready = True
            if now >= next_level:
                emit({'event': 'levels', 'left_dbfs': round(l_db, 1), 'right_dbfs': round(r_db, 1)}, now)
                next_level = now + .24
            # Favor a working channel without cancelling out-of-phase stereo.
            if r_db - l_db > 6:
                channel = 1
            elif l_db - r_db > 6:
                channel = 0
            chosen = right if channel else left
            peak = max(peak,max(chosen),-min(chosen))
            clipped += sum(abs(x)>=32760 for x in chosen)
            if now >= next_signal:
                signal_info = dict(event='signal', monotonic_ms=round(now*1000),
                                   peakDb=round(20*math.log10(max(1,peak)/32768),1),
                                   clipping=clipped>0, noiseDb=round(getattr(decoder.end,'floor',-96.),1))
                emit(signal_info,now)
                if now >= getattr(diagnostics,'next_signal',0):
                    diagnostics.publish(signal_info)
                    diagnostics.next_signal = now+10
                next_signal = now+1
                clipped = peak = 0
            if sys.byteorder != 'little':
                chosen.byteswap()
            events = decoder.feed(chosen.tobytes(), now, r_db if channel else l_db)
            for event in events:
                if event['event']=='interrupt':
                    emit(event,now)
                    diagnostics.publish(event)
            oldest_action = min((e['monotonic_ms']/1000 for e in events
                                 if e['event'] in ('wake','command')), default=now)
            if time.monotonic() - oldest_action > MAX_AUDIO_AGE:
                record_gap('decoding exceeded freshness deadline', now)
                decoder.reset()
                if awake:
                    emit({'event': 'timeout', 'cause': 'audio_gap'}, now)
                continue
            for event in events:
                if event['event']=='interrupt':
                    continue
                if event['event'] == 'recognition':
                    diagnostics.publish(event)
                emit(event, event.get('monotonic_ms', round(now * 1000))/1000)
    finally:
        if capture.poll() is None:
            capture.terminate()
        try:
            capture.wait(timeout=1)
        except subprocess.TimeoutExpired:
            capture.kill()
            capture.wait()
        if 'reader' in locals():
            reader.join(timeout=1)
        capture.stdout.close()
        signal.signal(signal.SIGTERM, previous_handler)


def listener_options(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--device')
    parser.add_argument('--model', required=True, type=Path)
    parser.add_argument('--rate', type=int, choices=(16000, 32000, 44100, 48000))
    parser.add_argument('--channels', type=int, choices=(1, 2, 6))
    opts = parser.parse_args(argv)
    profile = (opts.device, opts.rate, opts.channels)
    # A dashboard already running during this upgrade still supplies its old
    # hard-coded profile. Migrate that launch without restarting mapping.
    if opts.device in (None, RESPEAKER[0]) or profile == LEGACY_DASHBOARD:
        opts.device, opts.rate, opts.channels = RESPEAKER
    else:
        opts.rate = opts.rate or 48000
        opts.channels = opts.channels or 2
    return opts


if __name__ == '__main__':
    try:
        listen(listener_options())
    except KeyboardInterrupt:
        pass
    except BrokenPipeError:
        pass
    except Exception as error:
        # Vosk raises plain Exception for several native model/recognizer errors.
        emit({'event': 'error', 'message': str(error)}, time.monotonic())
        sys.exit(1)
