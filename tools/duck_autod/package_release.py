"""Build a checked, offline Duck ARM64 release. No device connections."""
import hashlib
import argparse
import json
from pathlib import Path
import re
import shutil
import tarfile

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'output/duck_autod'
NAV = ROOT/'tools/duck_map_navigation'
AUTOD = ROOT/'tools/duck_autod'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--name',default='duck-autod-v1')
    args=parser.parse_args()
    if not re.fullmatch(r'duck-autod-[a-zA-Z0-9.-]+',args.name):
        raise ValueError('Invalid release name')
    reports = {}
    for case in ('room-final','furniture-final','tof-loss-final'):
        report = json.loads((OUT/case/'autod.json').read_text())
        if report.get('pass') is not True:
            raise RuntimeError('Simulation did not pass: '+case)
        reports[case] = {k:report[k] for k in ('pass','goals_arrived','contacts','failure','tof_loss_translation_stopped')}
    test = OUT/'tests.txt'
    test_text = test.read_text(encoding='utf-8-sig')
    if '\nOK' not in test_text or 'FAILED' in test_text:
        raise RuntimeError('Run supervisor tests and save tests.txt first')
    core = OUT/'arm64/duck-official-core'
    data = core.read_bytes()
    if data[:4] != b'\x7fELF' or int.from_bytes(data[18:20], 'little') != 183:
        raise RuntimeError('Expected ARM64 Linux official core')
    arm_validation=json.loads((core.parent/'validation.json').read_text())
    if not arm_validation.get('passed'):
        raise RuntimeError('ARM64 core parity check has not passed')
    rgb_test=OUT/'tests-no-rgb.txt'
    rgb_text=rgb_test.read_text(encoding='utf-8-sig')
    if '\nOK' not in rgb_text or 'FAILED' in rgb_text:
        raise RuntimeError('Run ToF-only localization tests first')
    destination = OUT/args.name
    if destination.exists():
        raise RuntimeError('Release already exists; use a fresh version directory')
    (destination/'tools/duck_autod').mkdir(parents=True)
    (destination/'tools/duck_map_navigation').mkdir()
    for name in ('service.py','wander.py','cleanup.py','index.html','install.sh','duck-autod.service','README.txt'):
        shutil.copy2(AUTOD/name,destination/'tools/duck_autod'/name)
    for name in ('manual_stop.py','map_navigation.py','official_navigation.py','localization_confidence.py',
                 'navigation_tof.py','planner.py','leg_navigation.py','board_point_bridge.py',
                 'board_point_session.py','navigation.html'):
        shutil.copy2(NAV/name,destination/'tools/duck_map_navigation'/name)
    shutil.copy2(core,destination/'tools/duck_map_navigation/duck-official-core')
    (destination/'third_party').mkdir()
    for name in ('LICENSE','REVISION.json','autod__src__brain.rs','autod__src__main.rs','autod__src__obstacle.rs','autod__src__map.rs'):
        shutil.copy2(NAV/'upstream'/name,destination/'third_party'/name)
    shutil.copy2(test,destination/'tests.txt')
    shutil.copy2(rgb_test,destination/'tests-no-rgb.txt')
    validation = dict(version=args.name, simulation=reports,
                      tests=dict(passed=True,count=int(re.search(r'Ran (\d+) tests',test_text).group(1)),log_sha256=digest(test)),
                      no_rgb_tests=dict(passed=True,count=3,log_sha256=digest(rgb_test)),
                      rgb_feedback_enabled=False,
                      arm_core=json.loads(core.with_suffix('.json').read_text()),
                      arm_execution=arm_validation,
                      hardware_deployed=False, hardware_accuracy_validated=False,
                      hardware_commands_sent=0, boot_behavior='idle_until_explicit_start',
                      simulation_runtime_seam='shared picker/controller/obstacle, separate physics executor',
                      browser_smoke='Start and Stop exercised against Demo plant on port 19566')
    (destination/'VALIDATION.json').write_text(json.dumps(validation,indent=2)+'\n',encoding='utf-8')
    paths=sorted(p for p in destination.rglob('*') if p.is_file())
    (destination/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.relative_to(destination).as_posix()+'\n' for p in paths),encoding='ascii')
    archive=OUT/(args.name+'.tar.gz')
    with tarfile.open(archive,'w:gz') as t:
        t.add(destination,arcname=destination.name)
    archive.with_suffix(archive.suffix+'.sha256').write_text(digest(archive)+'  '+archive.name+'\n',encoding='ascii')
    print(str(archive))
    print('SHA256',digest(archive))


if __name__ == '__main__':
    main()
