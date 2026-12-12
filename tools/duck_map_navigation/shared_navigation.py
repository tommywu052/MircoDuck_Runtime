"""Keep one manual-priority lease across every segment of a navigation route."""
from shared_control import ManualPriorityHardware, ControlRevoked


class NavigationHardware(ManualPriorityHardware):
    def __init__(self,path,marker,**kwargs):
        super().__init__(path,marker,client_name='navigation',**kwargs)
        self.route_held=False

    def begin_route(self):
        if self.route_held:raise RuntimeError('已有導航執行中')
        super().acquire()
        self.route_held=True

    def end_route(self):
        self.route_held=False
        super().release()

    def acquire(self):
        if not self.route_held:raise ControlRevoked('navigation_route_not_owned')
        self.ensure_control()

    def release(self):
        # A segment finishing must not open a gap in route ownership.
        pass


def shared_routes(base):
    class SharedRoutes(base):
        def start(self,*args,**kwargs):
            backend=self.driver.backend
            if not getattr(backend,'manual_priority',False):return super().start(*args,**kwargs)
            with self.lock:
                if self.active or getattr(self,'shared_running',False):raise ValueError('已有導航執行中')
                backend.check_ready()
                backend.begin_route()
                self.shared_running=True
                try:return super().start(*args,**kwargs)
                except Exception:
                    backend.end_route();self.shared_running=False
                    raise

        def run(self,run):
            try:return super().run(run)
            finally:
                backend=self.driver.backend
                if getattr(backend,'manual_priority',False):
                    # Even errors before the base route's try/finally release.
                    try:
                        self.driver.stop('route_cleanup')
                        if self.driver.worker:self.driver.worker.join(12)
                    finally:
                        with self.lock:
                            backend.end_route();self.shared_running=False;self.active=None

        def check(self,run):
            if hasattr(self.driver.backend,'ensure_control'):self.driver.backend.ensure_control()
            return super().check(run)

        def status(self):
            state=super().status()
            backend=self.driver.backend
            if hasattr(backend,'control_status'):
                try:
                    state['control']=backend.control_status()
                    if not self.active:backend.check_ready()
                except (OSError,ValueError,RuntimeError) as e:
                    state['can_start']=False
                    state['blockers']=state.get('blockers',[])+[str(e)]
                    state['problem']='；'.join(state['blockers'])
            return state
    return SharedRoutes
