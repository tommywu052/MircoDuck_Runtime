"""Single writer for continuous web commands, shared by every HTTP entry point."""
import threading
import time


class ControlGate:
    def __init__(self, controller, validate_client, clock=time.monotonic):
        self.controller = controller
        self.validate_client = validate_client
        self.clock = clock
        self.lock = threading.RLock()
        self.owner = None
        self.seen = 0.0
        self.rejected = 0

    def _disarmed(self):
        c = self.controller
        with c.lock:
            return c.mode in ('off', 'shadow') and not (c.feedback and c.feedback.enabled)

    def _client(self, body):
        client = self.validate_client(body.get('client'))
        if not client:
            raise ValueError('請重新整理控制頁，取得頁面識別碼。')
        return client

    def _allowed(self, client, explicit=False):
        if self.owner == client['id']:
            return True
        if not self._disarmed():
            return False
        return self.owner is None or explicit or self.clock()-self.seen >= 1.0

    def _commit(self, client):
        self.owner, self.seen = client['id'], self.clock()

    def command(self, body):
        with self.lock:
            client = self._client(body)
            if not self._allowed(client):
                self.rejected += 1
                return {'ok':True,'accepted':False,'reason':'另一個頁面正在控制 Duck；本頁指令未執行。',
                        'control_owner':self.owner}
            result = self.controller.command(**body)
            # A stale epoch/sequence must not acquire control or refresh its lease.
            if result.get('accepted'):
                self._commit(client)
            return result

    def mode(self, body):
        with self.lock:
            mode = body['mode']
            # The explicit emergency torque-off action remains available to all.
            if mode == 'off':
                return self.controller.set_mode(mode)
            client = self._client(body)
            if not self._allowed(client, explicit=True):
                raise ValueError('另一個頁面正在控制；請先卸力，再從本頁接管。')
            result = self.controller.set_mode(mode)
            self._commit(client)
            return result

    def claim(self, body):
        with self.lock:
            client = self._client(body)
            if not self._disarmed():
                raise ValueError('請先卸力，再切換控制頁。')
            with self.controller.lock:
                self.controller.twist = [0.0]*3
                self.controller.head = [0.0]*4
                self.controller.mouth = 0.0
            self._commit(client)
            return {'ok':True,'owner':self.owner}

    def status(self):
        with self.lock:
            result = self.controller.status()
            result['web_control'] = {'version':1,'owner':self.owner,
                'age_ms':max(0,(self.clock()-self.seen)*1000) if self.owner else None,
                'can_takeover':result['mode'] in ('off','shadow') and not result.get('enabled'),
                'rejected':self.rejected}
            return result
