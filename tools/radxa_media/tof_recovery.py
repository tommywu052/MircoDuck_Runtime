"""Bounded sensor-worker recovery; no motor, sound, or other I2C owners."""
import asyncio
import time


class RecoveryMixin:
    RETRY_DELAYS = (2., 5., 10.)

    def init_recovery(self):
        self.recovery_state = 'initializing'
        self.retry_count = 0
        self.generation = 0
        self.sequence = 0
        self.last_error = ''
        self.last_failure = ''
        self.retry_at = None
        self.healthy_since = None
        self.good_frames = 0
        self.command_started_at = 0.

    def recovery_status(self):
        now = time.monotonic()
        age = None if not self.last else max(0., now-self.last)
        return dict(state=self.recovery_state, attempt=self.retry_count,
                    max_retries=len(self.RETRY_DELAYS), last_error=self.last_error,
                    last_failure=self.last_failure,
                    generation=self.generation, frame_age_s=age,
                    ready=self.recovery_state == 'ready' and age is not None and age <= .6,
                    retry_in_s=None if self.retry_at is None else max(0., self.retry_at-now))

    def publish_health(self):
        self.broadcast(dict(jsonrpc='2.0', method='tof.health', params=self.recovery_status()))

    def note_stage(self, stage):
        self.good_frames = 0
        self.healthy_since = None
        self.recovery_state = 'standby' if stage == 'standby' else 'verifying'
        self.publish_health()

    def note_frame(self, value):
        now = time.monotonic()
        if not self.last or now-self.last > .6:
            self.good_frames = 0
            self.healthy_since = None
        self.good_frames += 1
        if self.healthy_since is None:
            self.healthy_since = now
        if self.good_frames >= 3:
            self.recovery_state = 'ready'
            self.last_error = ''
        # Brief success must not allow an endless restart loop.
        if now-self.healthy_since >= 30.:
            self.retry_count = 0
        self.sequence += 1
        value['seq'] = self.sequence
        value['generation'] = self.generation

    async def read_worker_line(self, initializing, deadline):
        # Standby must still notice a later start command that hangs in the ULD.
        while True:
            try:
                return await asyncio.wait_for(self.child.stdout.readline(), .5)
            except asyncio.TimeoutError:
                now = time.monotonic()
                if initializing and now >= deadline:
                    raise RuntimeError('sensor initialization timed out')
                if self.commanded and now-max(self.last, self.command_started_at) >= 6.:
                    raise RuntimeError('sensor stopped producing frames')

    async def sensor(self):
        while True:
            self.generation += 1
            self.recovery_state = 'initializing'
            self.good_frames = 0
            self.last = 0.
            self.healthy_since = None
            self.retry_at = None
            self.publish_health()
            # sensor_once kills AND reaps the old worker before returning.
            await self.sensor_once()
            self.last_error = self.state
            self.last_failure = self.state
            if self.retry_count >= len(self.RETRY_DELAYS):
                self.recovery_state = 'failed'
                self.publish_health()
                print('ToF recovery exhausted; restart required: '+self.last_error, flush=True)
                return
            delay = self.RETRY_DELAYS[self.retry_count]
            self.retry_count += 1
            self.recovery_state = 'retrying'
            self.retry_at = time.monotonic()+delay
            self.publish_health()
            print(f'ToF retry {self.retry_count}/{len(self.RETRY_DELAYS)} in {delay:g}s: {self.last_error}', flush=True)
            await asyncio.sleep(delay)
