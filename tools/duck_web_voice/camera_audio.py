"""Local-only wake word and speech detection; no cloud calls or downloads."""
from pathlib import Path
import os
import numpy as np
from scipy.signal import resample_poly, firwin

# The same FIR as scipy's default, built once rather than every 80 ms.
WAKE_RESAMPLE_FIR=firwin(61,1/3,window=('kaiser',5.0)).astype(np.float32)


class Detector:
    def __init__(self, models, threshold=.5):
        from openwakeword.model import Model
        from openwakeword.vad import VAD
        p = Path(models)
        backend=os.environ.get('RADXA_WAKE_BACKEND','onnx')
        if backend not in ('onnx','tflite'):raise ValueError('Unsupported wake backend')
        suffix='.tflite' if backend=='tflite' else '.onnx'
        self.wake = Model(wakeword_models=[str(p/('hey_jarvis_v0.1'+suffix))],
            inference_framework=backend, melspec_model_path=str(p/('melspectrogram'+suffix)),
            embedding_model_path=str(p/('embedding_model'+suffix)), ncpu=1)
        self.vad = VAD(model_path=str(p/'silero_vad.onnx'), n_threads=1)
        self.threshold = threshold
        self.standby_frames = 2 if os.environ.get('RADXA_LOCAL')=='1' else 1
        # Experimental: ambient activity can keep it open; require explicit opt-in.
        self.standby_activity_gate=os.environ.get('RADXA_LOCAL')=='1' and os.environ.get('RADXA_WAKE_ACTIVITY_GATE','0')=='1'

    def reset(self):
        self.wake.reset()
        self.vad.reset_states()

    def analyze(self, pcm, metrics, standby, sensitivity='sensitive'):
        data = np.frombuffer(pcm, dtype='<i2').astype(np.float32)
        data = np.clip(resample_poly(data, 2, 3,window=WAKE_RESAMPLE_FIR), -32768, 32767).astype(np.int16)
        sensitive = sensitivity == 'sensitive'
        # Recognition-only normalization: do not amplify board speaker playback.
        # The original microphone produces very low AC levels even after 48x DSP.
        gain = recognition_gain(data) if sensitive and not metrics.get('stream_gain') else 1.0
        data = np.clip(data.astype(np.float32)*gain, -32768, 32767).astype(np.int16)
        score = 0.0
        if standby:
            size=max(1280,len(data)//1280*1280) if getattr(self,'standby_frames',1)>1 else 1280
            for start in range(0,len(data)-size+1,size):
                prediction = self.wake.predict(data[start:start+size])
                score = max(score, float(max(prediction.values())))
        # VAD uses short windows so short words are not diluted by 4 s of silence.
        speech, tail = 0, False
        # Continuous standby only needs wake recognition; cloud VAD handles speech.
        for start in range(0, 0 if standby and metrics.get('stream_gain') else len(data)-479, 480):
            voiced = float(self.vad.predict(data[start:start+480])) >= (.25 if sensitive else .5)
            speech += int(voiced)
            if start >= len(data)-4800:
                tail |= voiced
        above_noise = metrics['band_rms'] >= 1 and (sensitive or
            not metrics['noise_calibrated'] or metrics['level_above_noise_db'] >= 3)
        return {'wake': score >= self.threshold, 'wake_score': score,
                'speech': speech >= 3 and above_noise, 'tail_speech': tail and above_noise,
                'recognition_gain': gain, 'speech_frames': speech,
                'vad_threshold': .25 if sensitive else .5, 'noise_gate_enabled': not sensitive}


def recognition_gain(data):
    data = np.asarray(data, dtype=np.float32)
    return float(max(1.0, min(8.0, 1500/max(1.0, float(np.sqrt(np.mean(data**2)))),
                             26000/max(1.0, float(np.max(abs(data)))))))


def boost_speech(pcm):
    data = np.frombuffer(pcm, dtype='<i2').astype(np.float32)
    return np.clip(data*recognition_gain(data), -32768, 32767).astype('<i2').tobytes()
