"""Exercise the current voice sound/melody renderer without opening a speaker."""
import hashlib
import io
from pathlib import Path
import uuid
import wave


async def render(arguments,directory):
    # Resolve the same voice module namespace as the production UI.
    import app
    from move_spec import validate_radxa_action
    from camera_sound import sound
    from server import SONGS
    args=validate_radxa_action(arguments)
    folder=Path(directory);folder.mkdir(parents=True,exist_ok=True)
    path=folder/(uuid.uuid4().hex+'.wav')
    if args['action']=='sing' and args.get('song')=='generated':
        from melody import render as render_melody
        data=await render_melody(args['melody']);path.write_bytes(data)
    else:
        name=args.get('sound','chirp') if args['action']=='sound' else SONGS[args.get('song','wistful')]
        pcm=sound(name)
        with wave.open(str(path),'wb') as f:
            f.setnchannels(1);f.setsampwidth(2);f.setframerate(24000);f.writeframes(pcm)
        data=path.read_bytes()
    with wave.open(io.BytesIO(data),'rb') as f:
        frames=f.getnframes();rate=f.getframerate();channels=f.getnchannels()
        pcm=f.readframes(frames)
    if not frames or not any(pcm):raise RuntimeError('Audio renderer returned silence or no frames')
    return dict(ok=True,state='rendered_offline',validation_level='audio_asset',
        frames=frames,sample_rate=rate,channels=channels,duration_s=frames/rate,
        sha256=hashlib.sha256(data).hexdigest(),audio_path=str(path),acoustic_verified=False,
        source='existing camera_sound.sound / melody.render',speaker_opened=False)
