"""Restore the pre-navigation runtime only after the operator supports and pauses Duck 1."""
import json
from pathlib import Path
import shlex
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'radxa_media'))
from remote import connect, run

SCRIPT = r'''
import hashlib,json,pathlib,shutil,socket,subprocess,time,tomllib,urllib.request
p=pathlib.Path
def rpc(method):
 with socket.socket(socket.AF_UNIX) as s:
  s.settimeout(4);s.connect('/run/robotd.sock')
  s.sendall((json.dumps(dict(jsonrpc='2.0',id=1,method=method,params={}))+'\n').encode())
  with s.makefile() as f:
   for line in f:
    v=json.loads(line)
    if method=='robot.subscribe' and v.get('method')=='robot.state':return v['params']
    if method!='robot.subscribe' and v.get('id')==1:
     assert 'error' not in v,v
     return v['result']
assert p('/sys/class/net/wlan0/address').read_text().strip()=='cc:c8:37:e3:da:e5'
identity=json.loads(p('/run/robotd/identity.json').read_text())
assert identity['exe']=='/opt/duck-navigation-ui/runtime/nav-isolated-v2-20261128/robotd'
before=rpc('robot.subscribe')
assert before['policy']=='held','Operator must support and pause before restart'
assert max(abs(x) for k in ('requested','applied') for x in before['move'][k])<.001
for port in (8093,8098):
 with urllib.request.urlopen(f'http://127.0.0.1:{port}/api/state',timeout=4) as f:
  state=json.load(f);assert not state.get('active'),f'Active controller on {port}'
prior=p('/opt/duck-navigation-ui/runtime/measured-20261128/robotd')
assert hashlib.sha256(prior.read_bytes()).hexdigest()=='a50940b67e4ed6c6def8076b6f216c96267eb42d02c921e763ab3f46b096a335'
config=p('/opt/microduck-soma/continuous/20261128-motion-refinement-v5/robotd-test.toml')
assert hashlib.sha256(config.read_bytes()).hexdigest()=='103bc46c77397a265c14b6450f1ab67b39700b24cbcf5a2dd412807a2ba040bb'
walk=p(tomllib.loads(config.read_text())['policy']['walk'])
assert hashlib.sha256(walk.read_bytes()).hexdigest()=='24267be20b81ecfea545512d1832f4c9a49d416dc35fde2314c8505760e99402'
override=p('/etc/systemd/system/robotd.service.d/zz-nav-isolated.conf')
assert '/opt/duck-navigation-ui/runtime/nav-isolated-v2-20261128/robotd' in override.read_text()
backup=p('/var/backups/duck-nav-r7-rollback-'+time.strftime('%Y%m%d-%H%M%S'));backup.mkdir()
shutil.copy2(override,backup/override.name)
(backup/'state-before.json').write_text(json.dumps(before))
override.unlink()
subprocess.run(['systemctl','daemon-reload'],check=True)
subprocess.run(['systemctl','restart','robotd'],check=True,timeout=20)
deadline=time.monotonic()+20
while time.monotonic()<deadline:
 try:
  after=rpc('robot.subscribe');health=rpc('robot.health')
  if health.get('healthy') and health.get('imu',{}).get('ready'):break
 except (OSError,ValueError):pass
 time.sleep(.25)
identity=json.loads(p('/run/robotd/identity.json').read_text())
assert identity['exe']==str(prior),identity
assert after['policy']=='held' and 'navigation_handoff' not in after
assert health['healthy']
report=dict(restored=True,identity=identity,walker=str(walk),health=health,policy=after['policy'],backup=str(backup),movement_commands_sent=0)
(backup/'result.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report))
'''

if __name__ == '__main__':
    out = Path('output/duck_rl_navigation/isolated-handoff-20261128/rollback')
    out.mkdir(parents=True, exist_ok=True)
    client = connect()
    try:
        code, stdout, stderr = run(client, 'python3 -c ' + shlex.quote(SCRIPT), sudo=True, timeout=50)
        (out/'rollback.log').write_text(stdout+stderr, encoding='utf-8')
        if code:
            raise RuntimeError(stderr or stdout)
        report = json.loads(stdout)
        (out/'result.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
        print(json.dumps(report))
    finally:
        client.close()
