"""Local, bounded noise suppression for 24 kHz board recordings."""
import numpy as np
from scipy import signal
from scipy.ndimage import uniform_filter, uniform_filter1d

RATE = 24000
WINDOW = 480
HOP = 240
FILTER = signal.butter(4, [120, 6000], btype='bandpass', fs=RATE, output='sos')


class StreamingNoiseReducer:
    """Calibrated spectral suppression with continuous overlap-add, 20 ms delay.

    The profile is frozen while speaking; sustained vowels never become noise.
    A nonzero gain floor and smoothed masks avoid hard gates and clipped words.
    """
    def __init__(self, profile, mode='spectral'):
        noise = np.asarray(profile['noise_power'], dtype=float)
        if (profile.get('sample_rate') != RATE or noise.shape != (WINDOW//2+1,)
                or not np.isfinite(noise).all() or (noise < 0).any()):
            raise ValueError('Invalid streaming noise profile')
        self.noise = noise
        if mode not in ('spectral', 'wiener'):
            raise ValueError('Unsupported noise suppression mode')
        self.mode = mode
        self.window = signal.windows.hann(WINDOW, sym=False)
        self.scale = self.window.sum()
        self.pending = np.zeros(HOP)
        self.output = np.zeros(HOP)
        self.overlap = np.zeros(HOP)
        self.mask = None
        self.power = None

    def process(self, samples):
        self.pending = np.concatenate((self.pending, samples))
        blocks = [self.output]
        while len(self.pending) >= WINDOW:
            spec = np.fft.rfft(self.pending[:WINDOW]*self.window)/self.scale
            power = abs(spec)**2
            # Average the observed spectrum across adjacent frames. Instantaneous
            # noise peaks otherwise produce speech-like modulation after masking.
            self.power = power if self.power is None else .3*power+.7*self.power
            power = self.power
            if self.mode == 'wiener':
                # Keep low-SNR consonants. The Hub speech model rejects residual
                # fan noise; spectral subtraction can erase these syllables.
                mask = np.maximum(.15, power/np.maximum(power+self.noise, 1e-12))
            else:
                mask = np.sqrt(np.maximum(.0225, 1.-1.3*self.noise/np.maximum(power, 1e-12)))
            mask = uniform_filter1d(mask, size=3, mode='nearest')
            if self.mask is not None:
                # Open quickly for consonants, close gradually between words.
                alpha = np.where(mask > self.mask, .85, .45)
                mask = alpha*mask+(1-alpha)*self.mask
            self.mask = mask
            clean = np.fft.irfft(spec*mask, n=WINDOW)*self.scale
            blocks.append(self.overlap+clean[:HOP])
            self.overlap = clean[HOP:]
            self.pending = self.pending[HOP:]
        available = np.concatenate(blocks)
        result, self.output = available[:len(samples)], available[len(samples):]
        return result


class StreamingInput:
    """Continuous filter and fixed gain: silence must stay quieter than speech.

    Normalizing every 80 ms independently made noise as loud as quiet speech.
    Keep the gain stable; expose raw levels so low SNR isn't hidden by gain.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.zi = None
        self.profile = None
        self.reducer = None
        self.profile_error = False
        self.noise_mode = 'spectral'

    def process(self, pcm, gain=8, profile=None, noise_mode='spectral'):
        raw = np.frombuffer(pcm, dtype='<i2').astype(np.float64)
        if self.zi is None:
            self.zi = signal.sosfilt_zi(FILTER)*raw[0]
        filtered, self.zi = signal.sosfilt(FILTER, raw, zi=self.zi)
        if profile is not self.profile or noise_mode != self.noise_mode:
            self.profile = profile
            self.noise_mode = noise_mode
            self.reducer = None
            self.profile_error = False
            if profile is not None:
                try:
                    self.reducer = StreamingNoiseReducer(profile, noise_mode)
                except (ValueError, KeyError, TypeError):
                    # An old/malformed profile must not interrupt live audio.
                    self.profile_error = True
        clean = self.reducer.process(filtered) if self.reducer else filtered
        amplified = clean*gain
        # Smooth peak protection, not per-frame normalization/noise gating.
        output = (28000*np.tanh(amplified/28000)).astype('<i2')
        rms = float(np.sqrt(np.mean(filtered**2)))
        noise = max(1., float((profile or {}).get('noise_rms', 1)))
        return output.tobytes(), {'input_dc':float(raw.mean()), 'input_ac_rms':float(np.std(raw)),
            'band_rms':rms, 'noise_rms':noise, 'noise_calibrated':profile is not None,
            'level_above_noise_db':float(20*np.log10(max(rms,1e-9)/noise)),
            'input_gain':gain, 'stream_gain':gain, 'recognition_gain':1,
            'noise_suppression': bool(self.reducer), 'noise_profile_invalid': self.profile_error,
            'noise_suppression_mode': self.noise_mode,
            'noise_suppression_delay_ms': 20 if self.reducer else 0,
            'suppressed_rms':float(np.sqrt(np.mean(clean**2))),
            'processed_rms':float(np.sqrt(np.mean(output.astype(float)**2))),
            'input_clip_fraction':float(np.mean(abs(raw)>=32760)),
            'limiter_fraction':float(np.mean(abs(amplified)>28000))}


def spectrum(pcm):
    raw = np.frombuffer(pcm, dtype='<i2').astype(np.float64)
    filtered = signal.sosfiltfilt(FILTER, raw - raw.mean())
    _, _, spec = signal.stft(filtered, fs=RATE, nperseg=WINDOW,
                             noverlap=WINDOW-HOP, boundary='zeros', padded=True)
    return raw, filtered, spec


def calibrate(pcm):
    _, filtered, spec = spectrum(pcm)
    # Ignore padded edge frames. Store statistics, never the recording.
    return {'sample_rate': RATE, 'noise_power': np.mean(abs(spec[:, 2:-2])**2, axis=1).tolist(),
            'noise_rms': float(np.sqrt(np.mean(filtered**2)))}


def process(pcm, profile=None):
    raw, filtered, spec = spectrum(pcm)
    power = abs(spec)**2
    calibrated = profile is not None
    if calibrated:
        noise = np.asarray(profile['noise_power'], dtype=float)
        if noise.shape != (WINDOW//2+1,) or not np.isfinite(noise).all() or (noise < 0).any():
            raise ValueError('Invalid noise profile')
        noise_rms = float(profile['noise_rms'])
    else:
        # Conservative fallback; calibration avoids mistaking sustained speech for noise.
        noise = np.quantile(power[:, 2:-2], .15, axis=1)
        noise_rms = float(np.quantile(np.sqrt(np.mean(filtered[:len(filtered)//HOP*HOP].reshape(-1,HOP)**2,axis=1)),.15))
    mask = np.sqrt(np.maximum(.04, 1.0-1.3*noise[:,None]/np.maximum(power,1e-12)))
    mask = uniform_filter(mask, size=(3,3), mode='nearest')
    _, clean = signal.istft(spec*mask, fs=RATE, nperseg=WINDOW, noverlap=WINDOW-HOP)
    clean = clean[:len(raw)]
    # Keep gain fixed over the utterance; no fast gain pumping during pauses.
    clean_rms = float(np.sqrt(np.mean(clean**2)))
    gain = min(48.0, 1500.0/max(1.0,clean_rms,2*noise_rms),
               26000.0/max(1.0,float(np.max(abs(clean)))))
    output = np.clip(clean*gain,-32768,32767).astype('<i2')
    band_rms = float(np.sqrt(np.mean(filtered**2)))
    above_noise_db = float(20*np.log10(max(band_rms,1e-9)/max(noise_rms,1e-9)))
    return output.tobytes(), {'input_dc':float(raw.mean()),
        'input_ac_rms':float(np.std(raw)), 'band_rms':band_rms,
        'noise_rms':noise_rms, 'level_above_noise_db':above_noise_db,
        'input_gain':gain, 'noise_calibrated':calibrated,
        'processed_rms':float(np.sqrt(np.mean(output.astype(float)**2))),
        'input_peak':float(np.max(abs(raw))),
        'input_clip_fraction':float(np.mean(abs(raw)>=32760))}
