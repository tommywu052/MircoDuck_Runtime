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
    target=OUT/'duck-autod-v2.4.1-native-flow-field'
    if target.exists():raise RuntimeError('Release already exists; preserve immutable bundle')
    brain=json.loads((OUT/'arm64/brain-validation.json').read_text())
    core=json.loads((OUT/'arm64/validation.json').read_text())
    assert brain['passed'] and core['passed']
    assert sha(OUT/'arm64/duck-autod-brain')==brain['arm_sha256']
    assert sha(OUT/'arm64/duck-official-core')==core['arm_sha256']
    tests=json.loads((OUT/'review-v24-floor50/native-runtime-handoff-validation.json').read_text())
    assert tests['tests']['failed']==0
    for name,digest in tests['source_sha256'].items():assert sha(ROOT/name)==digest, name
    shutil.copytree(OUT/'duck-autod-v2.3.1-dispatch',target,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc','SHA256SUMS'))
    dest=target/'tools/duck_autod'
    runtime_names=[p.name for p in dest.iterdir() if p.suffix=='.py']
    runtime_names+=['index.html','FULL_AUTOD.txt','install.sh','duck-autod.service']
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
    evidence=target/'v24-evidence';evidence.mkdir()
    for name in ('brain-validation.json','validation.json'):
        shutil.copy2(OUT/'arm64'/name,evidence/('arm-'+name))
    shutil.copy2(OUT/'review-v24-floor50/native-runtime-handoff-validation.json',evidence/'python-tests.json')
    sources=target/'v24-source'
    for relative in ('tools/duck_autod/native','tools/duck_map_navigation/official_core','tools/duck_map_navigation/upstream'):
        shutil.copytree(ROOT/relative,sources/relative,ignore=shutil.ignore_patterns('target','__pycache__'))
    validation=dict(version=target.name,release_kind='supervised field test',
        native_runtime_parity_verified=False,continuous_native_physics_validated=False,
        hardware_motion_tested=False,hardware_mouth_motion_verified=False,
        boot_behavior='idle_until_explicit_start',replaces_robotd_or_onnx=False,
        default_mode='unlocalized',rgb_feedback_enabled=False,
        forward_stop_m=.15,roll_floor_m=.50,
        features=['wander','head sounds','sound-linked mouth envelope','ground_pick','roulade',
                  'three-second backoff before sit','sit_toggle rise','passive native recovery handoff'],
        tests=tests,arm_brain=brain,arm_core=core,
        source_hashes={name:sha(SRC/name) for name in runtime_names})
    (target/'VALIDATION.json').write_text(json.dumps(validation,indent=2),encoding='utf-8')
    files=sorted(p for p in target.rglob('*') if p.is_file())
    (target/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in files),encoding='ascii')
    archive=target.parent/(target.name+'.tar.gz')
    with tarfile.open(archive,'w:gz') as tar:tar.add(target,arcname=target.name)
    archive.with_name(archive.name+'.sha256').write_text(sha(archive)+'  '+archive.name+'\n',encoding='ascii')
    print(archive)

if __name__=='__main__':main()
