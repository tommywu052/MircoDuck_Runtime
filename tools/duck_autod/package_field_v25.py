"""Build an idle field-test bundle; never installs or commands a robot."""
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/duck_autod'
SRC=ROOT/'tools/duck_autod'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    target=OUT/'duck-autod-v2.5-manual-priority-field'
    if target.exists():raise RuntimeError('Release already exists; preserve immutable bundle')
    brain=json.loads((OUT/'arm64/brain-validation.json').read_text())
    core=json.loads((OUT/'arm64/validation.json').read_text())
    assert brain['passed'] and core['passed']
    assert sha(OUT/'arm64/duck-autod-brain')==brain['arm_sha256']
    assert sha(OUT/'arm64/duck-official-core')==core['arm_sha256']
    tests=json.loads((OUT/'manual-priority-v25/validation.json').read_text())
    assert tests['tests']['failed']==0
    for name,digest in tests['source_sha256'].items():assert sha(ROOT/name)==digest, name
    shutil.copytree(OUT/'duck-autod-v2.3.1-dispatch',target,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc','SHA256SUMS'))
    dest=target/'tools/duck_autod'
    runtime_names=[p.name for p in dest.iterdir() if p.suffix=='.py']
    runtime_names+=['manual_priority.py','install_manual_proxy.py','index.html','FULL_AUTOD.txt','install.sh','duck-autod.service']
    for name in runtime_names:shutil.copy2(SRC/name,dest/name)
    unit=(dest/'duck-autod.service').read_text()
    assert 'ExecStart=/usr/bin/python3 /opt/duck-autod/current/tools/duck_autod/service.py --full-autod' in unit
    shutil.copy2(SRC/'FULL_AUTOD.txt',dest/'README.txt')
    shutil.copy2(OUT/'arm64/duck-autod-brain',dest/'duck-autod-brain')
    nav=target/'tools/duck_map_navigation'
    shutil.copy2(OUT/'arm64/duck-official-core',nav/'duck-official-core')
    shutil.copy2(ROOT/'tools/duck_map_navigation/official_navigation.py',nav/'official_navigation.py')
    skill_file=dest/'SKILLS_VALIDATION.json'
    skills=json.loads(skill_file.read_text())
    skills.update(continuous_sequence_passed=False,native_runtime_parity_verified=False,
                  roll_requirement='Positive fresh ToF floor across the corridor to 50 cm beyond the body front',
                  recovery='Original robotd owns ONNX switching and getup; autod observes readiness without enabling/disabling motors')
    skill_file.write_text(json.dumps(skills,indent=2),encoding='utf-8')
    evidence=target/'v25-evidence';evidence.mkdir()
    for name in ('brain-validation.json','validation.json'):
        shutil.copy2(OUT/'arm64'/name,evidence/('arm-'+name))
    shutil.copy2(OUT/'manual-priority-v25/validation.json',evidence/'python-tests.json')
    sources=target/'v25-source'
    for relative in ('tools/duck_autod/native','tools/duck_map_navigation/official_core','tools/duck_map_navigation/upstream'):
        shutil.copytree(ROOT/relative,sources/relative,ignore=shutil.ignore_patterns('target','__pycache__'))
    validation=dict(version=target.name,release_kind='supervised field test',
        native_runtime_parity_verified=False,continuous_native_physics_validated=False,
        hardware_motion_tested=False,hardware_mouth_motion_verified=False,
        boot_behavior='idle_until_explicit_start',replaces_robotd_or_onnx=False,
        manual_priority=True,stops_gamepad_during_demo=False,
        installation_note='One-time idle proxy upgrade restarts the proxy and reconnects padd; display start/stop never manages padd.service',
        default_mode='unlocalized',rgb_feedback_enabled=False,
        forward_stop_m=.15,roll_floor_m=.50,
        features=['wander','head sounds','sound-linked mouth envelope','ground_pick','roulade',
                  'three-second backoff before sit','sit_toggle rise','passive native recovery handoff','manual takeover on the shared ordered pad stream'],
        tests=tests,arm_brain=brain,arm_core=core,
        source_hashes={name:sha(SRC/name) for name in runtime_names})
    (target/'VALIDATION.json').write_text(json.dumps(validation,indent=2),encoding='utf-8')
    proxy=target/'manual-priority-proxy';proxy.mkdir()
    for name in ('board_voice_agent.py','autod_arbiter.py'):
        shutil.copy2(ROOT/'tools/radxa_media'/name,proxy/name)
    before=(OUT/'manual-priority-v25/board_voice_agent.before.py').read_bytes()
    manifest=dict(before_sha256=hashlib.sha256(before).hexdigest(),
        before_lf_sha256=hashlib.sha256(before.replace(b'\r\n',b'\n')).hexdigest(),
        after_sha256=sha(proxy/'board_voice_agent.py'),
        files={name:sha(proxy/name) for name in ('board_voice_agent.py','autod_arbiter.py')})
    (proxy/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    for name in ('tests-autod.txt','tests-existing-media.txt'):
        shutil.copy2(OUT/'manual-priority-v25'/name,evidence/name)
    files=sorted(p for p in target.rglob('*') if p.is_file())
    (target/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in files),encoding='ascii')
    archive=target.parent/(target.name+'.tar.gz')
    def permissions(info):
        if info.isdir() or info.name.endswith(('/duck-autod-brain','/duck-official-core','/install.sh')):info.mode=0o755
        else:info.mode=0o644
        return info
    with tarfile.open(archive,'w:gz') as tar:tar.add(target,arcname=target.name,filter=permissions)
    archive.with_name(archive.name+'.sha256').write_text(sha(archive)+'  '+archive.name+'\n',encoding='ascii')
    print(archive)

if __name__=='__main__':main()
