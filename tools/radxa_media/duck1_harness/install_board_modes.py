"""Install the two small scoped-session extensions on a running, idle Duck 1."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
from urllib.request import urlopen
from preflight import probe


def unit_path(unit, filename):
    pid=int(subprocess.check_output(['systemctl','show',unit,'-p','MainPID','--value'],text=True))
    if pid<=0:raise RuntimeError(unit+' is not running')
    proc=Path('/proc')/str(pid)
    args=(proc/'cmdline').read_bytes().decode().split(chr(0))
    path=next((Path(x) for x in args if Path(x).name==filename),None)
    if not path:raise RuntimeError(f'Cannot identify active {filename} in {unit}')
    return (proc/'cwd'/path).resolve(strict=True)


def main():
    args=argparse.ArgumentParser()
    args.add_argument('--install',action='store_true')
    install=args.parse_args().install
    if not probe()['ready']:raise RuntimeError('一號機未就緒，或有控制器使用中')
    paths={name:unit_path(unit,name) for unit,name in [('duck-mobile','mobile_remote.py'),('duck-autod','service.py')]}
    helper=paths['mobile_remote.py'].with_name('nooa_modes.py')
    package=Path(__file__).resolve().parent
    def installed():
        with urlopen('http://127.0.0.1:8096/api/nooa-capabilities',timeout=3) as response:
            return json.load(response).get('stop_owned') is True
    previous=helper.exists() and 'nooa.mode_start' in paths['mobile_remote.py'].read_text() and installed()
    if previous and helper.read_bytes()!=(package/helper.name).read_bytes():raise RuntimeError('板端場次交接版本與部署包不同')
    with tempfile.TemporaryDirectory() as tmp:
        stage=Path(tmp)
        # Some released Python files use CRLF. Apply the exact patch to a
        # normalized staging copy and retain the installed file's newline style.
        crlf_files=set()
        for name,p in paths.items():
            dest=stage/name
            shutil.copy2(p,dest)
            content=dest.read_bytes()
            if b'\r\n' in content:
                if b'\n' not in content.replace(b'\r\n',b''):
                    crlf_files.add(name)
                dest.write_bytes(content.replace(b'\r\n',b'\n'))
        for name in ('board-modes.patch','board-portable.patch','board-bounded-move.patch','board-near-tick.patch','board-control-snapshot.patch'):
            (stage/name).write_bytes((package/name).read_bytes().replace(b'\r\n',b'\n'))
        if not previous:
            subprocess.run(['patch','--batch','--forward','--fuzz=0','-p1','-i',str(stage/'board-modes.patch')],cwd=stage,check=True)
        bounded_already=previous and probe().get('bounded_move_ms')==200
        near_already=bounded_already and probe().get('near_pulse_ms')==100
        if near_already and probe().get('control_snapshot')==1:return print('共用技能、近距命令與行進中淨空快照已就緒。')
        patch=['patch','--fuzz=0','-p1','-i',str(stage/'board-portable.patch')]
        portable_already=bounded_already or (previous and subprocess.run(patch+['--reverse','--dry-run','--force'],cwd=stage,capture_output=True).returncode==0)
        if not portable_already:subprocess.run(patch+['--batch','--forward'],cwd=stage,check=True)
        if not bounded_already:
            subprocess.run(['patch','--batch','--forward','--fuzz=0','-p1','-i',str(stage/'board-bounded-move.patch')],cwd=stage,check=True)
        mobile=stage/'mobile_remote.py'
        if not near_already:
            subprocess.run(['patch','--batch','--forward','--fuzz=0','-p1','-i',str(stage/'board-near-tick.patch')],cwd=stage,check=True)
            capability="'bounded_move_ms':200"
            source=mobile.read_text()
            if source.count(capability)!=1:raise RuntimeError('無法確認現有速度命令協定')
            mobile.write_text(source.replace(capability,capability+",'near_pulse_ms':100"))
        subprocess.run(['patch','--batch','--forward','--fuzz=0','-p1','-i',str(stage/'board-control-snapshot.patch')],cwd=stage,check=True)
        source=mobile.read_text()
        capability="'near_pulse_ms':100"
        if source.count(capability)!=1:raise RuntimeError('無法確認現有速度命令協定')
        mobile.write_text(source.replace(capability,capability+",'control_snapshot':1"))
        shutil.copy2(package/helper.name,stage/helper.name)
        for name in crlf_files:
            dest=stage/name
            dest.write_bytes(dest.read_bytes().replace(b'\n',b'\r\n'))
        for script in stage.glob('*.py'):compile(script.read_bytes(),str(script),'exec')
        if not install:return print('部署前檢查通過，尚未寫入或重啟服務。')
        if not probe()['ready']:raise RuntimeError('部署前控制權已變更')
        backup=Path(tempfile.mkdtemp(prefix='microduck-nooa-',dir='/var/backups'))
        files={'mobile_remote.py':paths['mobile_remote.py']} if portable_already else {**paths,helper.name:helper}
        services=['duck-mobile'] if portable_already else ['duck-autod','duck-mobile']
        for name,p in files.items():
            if p.exists():shutil.copy2(p,backup/name)
        def replace(src,dst):
            with tempfile.NamedTemporaryFile(dir=dst.parent,delete=False) as f:temp=Path(f.name)
            try:
                shutil.copy2(src,temp);os.replace(temp,dst)
            finally:temp.unlink(missing_ok=True)
        try:
            for name,dest in files.items():replace(stage/name,dest)
            subprocess.run(['systemctl','restart',*services],check=True)
            for _ in range(20):
                try:
                    if installed() and probe().get('control_snapshot')==1:break
                except OSError:pass
                time.sleep(1)
            else:raise RuntimeError('服務重新啟動後未回報')
        except BaseException:
            for name,dest in files.items():
                if (backup/name).exists():replace(backup/name,dest)
                elif name==helper.name:dest.unlink(missing_ok=True)
            subprocess.run(['systemctl','restart',*services],check=True)
            raise
        print('已安裝。備份目錄',backup)


if __name__=='__main__':main()
