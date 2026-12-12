"""Bounded note-list to duck WAV rendering. Model text is never executable code."""
from array import array
import asyncio
import io
import os
from pathlib import Path
import tempfile
import wave

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SYNTH = ROOT / 'output/joycon/voice-build/release/sounds.exe'
BOARD_SYNTH = Path('/opt/robot/daemon/current/bin/sounds')


def synth_path():
    configured = os.environ.get('DUCK_SOUNDS_BIN')
    if configured:
        return Path(configured)
    return BOARD_SYNTH if BOARD_SYNTH.is_file() else DEFAULT_SYNTH


def validate_notes(notes, check_duration=True):
    if not isinstance(notes, list) or not 3 <= len(notes) <= 24:
        raise ValueError('旋律須為3至24個音符。')
    for note in notes:
        if not isinstance(note, dict) or set(note) != {'midi', 'duration_ms'}:
            raise ValueError('音符欄位錯誤。')
        if type(note['midi']) is not int or not 48 <= note['midi'] <= 84:
            raise ValueError('音高須介於MIDI 48至84。')
        if type(note['duration_ms']) is not int or not 100 <= note['duration_ms'] <= 1500:
            raise ValueError('每個音符須為100至1500毫秒。')
    total = sum(n['duration_ms'] for n in notes)
    if check_duration and not 3000 <= total <= 5000:
        raise ValueError('旋律總長須介於3至5秒。')
    return total


def normalize_notes(notes):
    """Fit otherwise-valid notes to four seconds when the model miscounts totals."""
    total = validate_notes(notes, check_duration=False)
    if 3000 <= total <= 5000:
        return [dict(note) for note in notes]
    durations = [max(100, min(1500, round(n['duration_ms']*4000/total))) for n in notes]
    difference = 4000-sum(durations)
    while difference:
        candidates = [i for i, d in enumerate(durations) if d<1500] if difference>0 else [i for i, d in enumerate(durations) if d>100]
        step = max(1, abs(difference)//len(candidates))
        for i in candidates:
            change = min(step, abs(difference), 1500-durations[i] if difference>0 else durations[i]-100)
            change *= 1 if difference>0 else -1
            durations[i] += change; difference -= change
            if not difference: break
    result = [dict(midi=n['midi'], duration_ms=d) for n, d in zip(notes, durations)]
    validate_notes(result)
    return result


def score_text(notes):
    validate_notes(notes)
    lines = ['name: Model approximate melody', 'bpm: 60', 'dynamic mf', 'vowel ah']
    # Flats avoid '#' (the score parser's comment delimiter).
    names = ['C', 'Db', 'D', 'Eb', 'E', 'F', 'Gb', 'G', 'Ab', 'A', 'Bb', 'B']
    for n in notes:
        pitch = names[n['midi'] % 12] + str(n['midi'] // 12 - 1)
        gap = min(.06, n['duration_ms']/1000 * .12)
        lines += [f"chord {n['duration_ms']/1000-gap:.4f} - - - {pitch}", f'rest {gap:.4f}']
    return '\n'.join(lines) + '\n'


async def render(notes):
    total = validate_notes(notes)
    synth = synth_path()
    if not synth.is_file():
        raise RuntimeError('鴨聲合成器尚未安裝；請設定 DUCK_SOUNDS_BIN。')
    with tempfile.TemporaryDirectory(prefix='duck-melody-') as directory:
        score = Path(directory) / 'melody.duckscore'
        output = Path(directory) / 'melody.wav'
        score.write_text(score_text(notes), encoding='utf-8')
        process = await asyncio.create_subprocess_exec(str(synth), 'chorale', '--voices', '1',
            '--seeds', '2425421631', '--score', str(score), '--room', '0', '--rolloff', '300',
            '--out', str(output), stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE)
        try:
            await asyncio.wait_for(process.communicate(), timeout=15)
        finally:
            if process.returncode is None:
                process.kill()
                await process.wait()
        if process.returncode != 0:
            raise RuntimeError('鴨聲旋律合成失敗。')
        with wave.open(str(output), 'rb') as wav:
            if (wav.getnchannels(), wav.getsampwidth(), wav.getframerate()) != (1, 2, 48000):
                raise RuntimeError('合成音訊格式錯誤。')
            frames = min(5000, total + 150) * 48
            pcm = array('h', wav.readframes(frames))
        fade = min(len(pcm), 3840)
        for i in range(fade):
            pcm[len(pcm)-fade+i] = int(pcm[len(pcm)-fade+i] * (1-i/(fade-1)))
        buffer = io.BytesIO()
        with wave.open(buffer, 'wb') as wav:
            wav.setnchannels(1); wav.setsampwidth(2); wav.setframerate(48000)
            wav.writeframes(pcm.tobytes())
        return buffer.getvalue()
