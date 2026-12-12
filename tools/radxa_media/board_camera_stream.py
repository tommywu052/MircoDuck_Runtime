"""On-demand CSI capture helper. Only raw frames go to its SSH stdout."""
import subprocess
import struct
import sys
import time
import os
import signal
import threading
import argparse


def capture(manage_engine=False, session_seconds=20):
    def stop(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGHUP, stop)
    activity = [time.monotonic()]
    output_activity = [time.monotonic()]
    started = time.monotonic()
    def watchdog():
        while True:
            time.sleep(.5)
            if (os.getppid() == 1 or time.monotonic()-activity[0] > 12
                    or time.monotonic()-output_activity[0] > 12
                    or (session_seconds and time.monotonic()-started > session_seconds)):
                os.kill(os.getpid(), signal.SIGTERM)
                return
    threading.Thread(target=watchdog, daemon=True).start()
    if manage_engine:
        def input_closed():
            while os.read(sys.stdin.fileno(), 1):
                pass
            os.kill(os.getpid(), signal.SIGTERM)
        threading.Thread(target=input_closed, daemon=True).start()
    command = ['v4l2-ctl', '-d', '/dev/video0',
        '--set-fmt-video=width=640,height=360,pixelformat=UYVY',
        '--stream-mmap=4', '--stream-to=-']
    if manage_engine:
        command.append('--stream-skip=15')  # Let cold auto-exposure settle.
    timestamped = os.path.isfile('/usr/local/lib/microduck-camera/capture_rgb_stream')
    if timestamped:
        command = ['/usr/local/lib/microduck-camera/capture_rgb_stream', str(session_seconds or 3600)]
    process = subprocess.Popen(command,
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    frame_size = 640*360*2
    last_sent = 0.
    condition = threading.Condition()
    latest = [None, 0, False, None]
    def capture():
        try:
            while True:
                metadata = None
                if timestamped:
                    header = bytearray()
                    while len(header) < 32:
                        part = process.stdout.read(32-len(header))
                        if not part: return
                        header.extend(part)
                    magic, size, stamp, dequeued, seq, flags = struct.unpack('!4sIQQII', header)
                    if magic != b'DUTS' or size != frame_size: return
                    metadata = bytes(header)
                frame = bytearray()
                while len(frame) < frame_size:
                    chunk = process.stdout.read(frame_size-len(frame))
                    if not chunk:
                        return
                    frame.extend(chunk)
                activity[0] = time.monotonic()
                with condition:
                    latest[0] = bytes(frame)
                    latest[3] = metadata
                    latest[1] += 1
                    condition.notify_all()
        finally:
            with condition:
                latest[2] = True
                condition.notify_all()
    # Always drain V4L2 locally. A slow SSH consumer must never block the ISP's
    # capture-buffer return path; keep only the latest complete frame.
    threading.Thread(target=capture, daemon=True).start()
    sequence = 0
    try:
        while True:
            with condition:
                condition.wait_for(lambda: latest[1] != sequence or latest[2])
                if latest[1] == sequence:
                    return
                frame, sequence, metadata = latest[0], latest[1], latest[3]
            now = time.monotonic()
            if now-last_sent < .2:
                time.sleep(.2-(now-last_sent))
                with condition:
                    frame, sequence, metadata = latest[0], latest[1], latest[3]
            sys.stdout.buffer.write(metadata or struct.pack('!4sI', b'DUCK', len(frame)))
            sys.stdout.buffer.write(frame)
            sys.stdout.buffer.flush()
            output_activity[0] = time.monotonic()
            last_sent = time.monotonic()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manage-engine', action='store_true')
    parser.add_argument('--session-seconds', type=int, default=20)
    args = parser.parse_args()
    if not args.manage_engine:
        capture(session_seconds=args.session_seconds)
        return
    def stop(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGHUP, stop)
    try:
        subprocess.run(['systemctl', 'start', 'rkaiq_3A.service'], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)
        # Type=forking returns before the 3A server subscribes to stream-start.
        # Starting V4L2 first can lose that event and leave exposure uninitialized.
        time.sleep(2)
        capture(manage_engine=True, session_seconds=args.session_seconds)
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
        subprocess.run(['systemctl', 'stop', 'rkaiq_3A.service'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)


if __name__ == '__main__':
    main()
