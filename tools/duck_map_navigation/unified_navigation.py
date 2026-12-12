"""Optional single-page legacy/RL routing. Selection never acquires motors.

Enable explicitly with map_navigation --rl-walker; defaults to the legacy
controller on each service start. RL retains its model/telemetry preflight.
"""
from pathlib import Path

import map_navigation as maps
from rl_map_navigation import RLRouteManager


class UnifiedRouteManager(RLRouteManager):
    def __init__(self, driver, feed, runs, *, walker, policy_port=8098, advisory_map=False):
        self.navigation_controller = 'legacy'
        super().__init__(driver, feed, runs, walker=walker, policy_port=policy_port, routing='astar')
        self.advisory_map = advisory_map

    def select_controller(self, controller):
        if controller not in ('legacy', 'rl'):
            raise ValueError('未知導航控制方式')
        with self.lock:
            if (self.active or self.driver.active or getattr(self, 'shared_running', False)
                    or (self.worker and self.worker.is_alive())):
                raise ValueError('請等待目前導航停止，再切換控制方式')
            if controller != self.navigation_controller:
                self.navigation_controller = controller
                self.preview = None
            return dict(controller=controller, needs_preview=self.preview is None,
                        problem=self.preflight_error if controller == 'rl' else '')

    def plan(self, goal, arrival_yaw=None):
        with self.lock:
            base = RLRouteManager if self.navigation_controller == 'rl' else maps.RouteManager
            plan = base.plan(self, goal, arrival_yaw)
            plan['navigation_controller'] = self.navigation_controller
            return plan

    def entry_snapshot(self):
        base = RLRouteManager if self.navigation_controller == 'rl' else maps.RouteManager
        return base.entry_snapshot(self)

    def start(self, plan_id):
        with self.lock:
            if not self.preview or self.preview.get('navigation_controller') != self.navigation_controller:
                raise ValueError('控制方式已更換，請重新預覽路線')
            base = RLRouteManager if self.navigation_controller == 'rl' else maps.RouteManager
            return base.start(self, plan_id)

    def run(self, run):
        # The plan pins the controller even during worker cleanup.
        mode = run['plan']['navigation_controller']
        base = RLRouteManager if mode == 'rl' else maps.RouteManager
        return base.run(self, run)

    def stop(self, reason='operator_stop'):
        base = RLRouteManager if self.navigation_controller == 'rl' else maps.RouteManager
        return base.stop(self, reason)

    def status(self):
        with self.lock:
            base = RLRouteManager if self.navigation_controller == 'rl' else maps.RouteManager
            value = base.status(self)
            value.update(navigation_controller=self.navigation_controller,
                         controller_selection_available=True,
                         rl_available=not bool(self.preflight_error),
                         rl_problem=self.preflight_error)
            return value

    def transform_page(self, page):
        # Keep the original drawing, grid selection, preview, start, and stop.
        controls = '''<label>導航控制方式
<select id="navigation-controller" style="width:100%;padding:10px;background:#223f50;color:white">
<option value="legacy">原導航</option><option value="rl">RL 避障導航</option></select></label>
<small id="controller-description" aria-live="polite"></small><hr>'''
        page = page.replace('<aside class="panel">', '<aside class="panel">'+controls, 1)
        page = page.replace("$('arrival-mode').disabled=active;",
                            "$('arrival-mode').disabled=active||state?.navigation_controller==='rl';renderController();")
        page = page.replace('每段最多 30 cm，段間會停穩並更新位置。',
                            '原導航按短段追點；RL 導航沿 A* 路線連續追點，由即時 ToF 調整速度。')
        page = page.replace('可選抵達朝向（容許差 10°）；轉向後會再次檢查位置。',
                            '原導航可選抵達朝向；RL 版先驗證位置抵達與停穩，不指定最後朝向。')
        page = page.replace('已完成 ${state.active.legs} 段',
                            "${state.navigation_controller==='rl'?(state.active.phase==='holding'?'等待資料恢復，保留目標':state.active.phase==='settling'?'停步確認落點':'RL 連續導航中'):'已完成 '+state.active.legs+' 段'}")
        script = (Path(__file__).parent/'controller_selection.js').read_text(encoding='utf-8')
        return page.replace('</script>', script+'\n</script>', 1)
