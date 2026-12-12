"""Exercise actual HTTP preview/start, worker, follower and stop on an in-memory plant.

No robot sockets or model qualification. This specifically catches accepted
requests whose background route crashes before dispatching movement.
"""
import argparse
import http.client
import json
from pathlib import Path
import re
import threading
import time

import leg_navigation as leg
import map_navigation as maps
from shared_navigation import shared_routes
from unified_navigation import UnifiedRouteManager

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    backend=leg.Demo()
    driver=leg.Manager(backend,Path('unused-core'),a.out/'segments')
    grid=dict(width=60,height=60,res_m=.05,origin=[-1.,-1.],cells='.'*3600)
    feed=maps.MapFeed(driver,grid)
    driver.command_filter=feed.filter_command
    manager=shared_routes(UnifiedRouteManager)(driver,feed,a.out/'routes',walker=Path('unused-walker'))
    server=maps.server(manager,'127.0.0.1',0)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    client=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
    try:
        client.request('GET','/');page=client.getresponse().read().decode()
        token=re.search("const token='([^']+)'",page)[1]
        def request(method,path,data=None):
            headers={'Content-Type':'application/json','X-Control-Token':token,
                     'Origin':f'http://127.0.0.1:{server.server_port}'}
            client.request(method,path,None if data is None else json.dumps(data),headers)
            r=client.getresponse();v=json.loads(r.read())
            if r.status!=200:raise RuntimeError(v)
            return v
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            status=request('GET','/api/state')
            if status['can_start']:break
            time.sleep(.1)
        assert status['can_start'],status['problem']
        pose=status['pose'];goal=[pose[0]+.25,pose[1]]
        preview=request('POST','/api/plan',{'goal':goal})
        accepted=request('POST','/api/start',{'plan_id':preview['id']})
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            status=request('GET','/api/state')
            if (status.get('last_result') or {}).get('id')==accepted['id']:break
            time.sleep(.1)
        result=status.get('last_result')
        assert result and result['id']==accepted['id'], 'No completed route'
        assert backend.calls.count('robot.move')>0,'No movement dispatched'
        assert backend.calls.count('robot.stop')>0,'No stopping dispatched'
        assert backend.p[0]>.1,backend.p
        assert backend.command==[0.,0.,0.]
        report=dict(passed=True,controller='legacy',http_start_accepted=True,
                    moves=backend.calls.count('robot.move'),stops=backend.calls.count('robot.stop'),
                    plant_endpoint=backend.p,result=result,physical_movement_commands=0,
                    physics_simulation=False)
        (a.out/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(json.dumps({k:v for k,v in report.items() if k!='result'}))
    finally:
        client.close();server.shutdown();server.server_close();manager.close();thread.join(2)

if __name__=='__main__':main()
