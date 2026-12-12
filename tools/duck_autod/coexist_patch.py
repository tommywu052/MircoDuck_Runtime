"""Narrow checked edits, applicable to the latest deployed navigation revision."""
from pathlib import Path

def replace_once(text,old,new):
    if text.count(old)!=1:raise RuntimeError('Unrecognized navigation source: '+old[:100])
    return text.replace(old,new,1)

def feed_source(text):
    text=replace_once(text,'class MapFeed:\n','class MapFeed:\n    tof_owner = "map-navigation"\n')
    if text.count("owner='map-navigation'")!=2:raise RuntimeError('Unexpected ToF ownership call sites')
    return text.replace("owner='map-navigation'","owner=self.tof_owner")

def map_source(text):
    text=feed_source(text)
    text=replace_once(text,"    backend=leg.Demo() if a.demo_grid else leg.Hardware('/run/robotd.sock',a.runs/'control-owner.json')",
        "    from shared_navigation import NavigationHardware, shared_routes\n    backend=leg.Demo() if a.demo_grid else NavigationHardware('/run/robotd.sock',a.runs/'control-owner.json')")
    text=replace_once(text,"    manager=RouteManager(driver,feed,a.runs/'map-routes',advisory_map=a.advisory_map);http=server(manager,a.host,a.port)",
        "    manager=shared_routes(RouteManager)(driver,feed,a.runs/'map-routes',advisory_map=a.advisory_map);http=server(manager,a.host,a.port)")
    return text

def leg_source(text):
    text=replace_once(text,"        with self.command_lock:self.backend.call('robot.stop')",
        "        with self.command_lock:\n            if not getattr(self.backend,'revoked',False):\n                try:self.backend.call('robot.stop')\n                except RuntimeError:\n                    if not getattr(self.backend,'revoked',False):raise")
    text=replace_once(text,'    def check(self,run,expected=None,last_write=0.):\n',
        "    def check(self,run,expected=None,last_write=0.):\n        if hasattr(self.backend,'ensure_control'):self.backend.ensure_control()\n")
    text=replace_once(text,"            if not self.backend.demo and (getattr(self,'require_manual_stop',False) or getattr(self,'monitor_manual_stop',False)):",
        "            if not self.backend.demo and not getattr(self.backend,'manual_priority',False) and (getattr(self,'require_manual_stop',False) or getattr(self,'monitor_manual_stop',False)):")
    text=replace_once(text,"                for _ in range(3):\n                    try:self.backend.call('robot.stop');stops.append('acknowledged')",
        "                for _ in range(3):\n                    if getattr(self.backend,'revoked',False):break\n                    try:self.backend.call('robot.stop');stops.append('acknowledged')")
    text=replace_once(text,"            if release_error or stops!=['acknowledged']*3:",
        "            revoked=getattr(self.backend,'revoked',False)\n            if revoked:result=self.backend.revoke_reason\n            if release_error or (not revoked and stops!=['acknowledged']*3):")
    return text

def apply(directory):
    directory=Path(directory)
    for name,change in [('map_navigation.py',map_source),('leg_navigation.py',leg_source)]:
        p=directory/name;p.write_text(change(p.read_text(encoding='utf-8')),encoding='utf-8')
