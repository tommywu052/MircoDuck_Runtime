"""Prepare an offline review bundle; this does not approve or deploy hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/duck_autod'
SOURCE=ROOT/'tools/duck_autod'


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--review',type=Path,required=True)
    p.add_argument('--actions',type=Path,required=True);a=p.parse_args()
    review=json.loads((a.review/'validation.json').read_text(encoding='utf-8'))
    actions=json.loads((a.actions/'validation.json').read_text(encoding='utf-8'))
    if not review['physics'].get('pass') or not review['physics'].get('random_autonomy'):
        raise RuntimeError('Random personality PhysX run did not pass')
    if not actions['physics'].get('pass') or not actions['physics'].get('action_coverage'):
        raise RuntimeError('Explicit action PhysX coverage did not pass')
    hashes=json.loads((Path(review['run'])/'run-source-hashes.json').read_text())
    for name,expected in hashes.items():
        source=Path(name) if Path(name).is_absolute() else ROOT/name
        if digest(source)!=expected:raise RuntimeError('Tested source changed: '+name)
    for name in ('tests-behaviour.txt','tests-no-rgb.txt','tests.txt'):
        text=(OUT/name).read_text(encoding='utf-8-sig')
        if '\nOK' not in text or 'FAILED' in text:raise RuntimeError('Failed checks: '+name)
    native=(OUT/'tests-native-brain.txt').read_text(encoding='utf-8-sig')
    if '36 passed; 0 failed' not in native:raise RuntimeError('Native brain tests missing')
    arm=json.loads((OUT/'arm64/brain-validation.json').read_text())
    binary=OUT/'arm64/duck-autod-brain'
    if not arm['passed'] or arm['arm_sha256']!=digest(binary) or len(arm['states_seen'])<6:
        raise RuntimeError('ARM parity missing or stale')
    target=OUT/'duck-autod-v2-personality-review'
    if target.exists():raise RuntimeError('Review package already exists')
    shutil.copytree(OUT/'duck-autod-v1.1-norgb',target)
    dest=target/'tools/duck_autod'
    for name in ('service.py','full_service.py','behaviour.py','cleanup.py','index.html','FULL_AUTOD.txt'):
        shutil.copy2(SOURCE/name,dest/name)
    shutil.copy2(binary,dest/'duck-autod-brain')
    unit=(SOURCE/'duck-autod.service').read_text().replace('autonomous wandering','autonomous personality')
    unit=unit.replace('tools/duck_autod/service.py\n','tools/duck_autod/service.py --full-autod\n')
    (dest/'duck-autod.service').write_text(unit,encoding='utf-8')
    installer=(SOURCE/'install.sh').read_text()
    installer=installer.replace('STAMP=$(date', 'chmod +x tools/duck_autod/duck-autod-brain\nSTAMP=$(date')
    installer=installer.replace('"$RELEASE/tools/duck_map_navigation/duck-official-core" </dev/null >/dev/null',
        '"$RELEASE/tools/duck_map_navigation/duck-official-core" </dev/null >/dev/null\n"$RELEASE/tools/duck_autod/duck-autod-brain" </dev/null >/dev/null')
    (dest/'install.sh').write_text(installer,encoding='utf-8',newline='\n')
    shutil.copy2(SOURCE/'FULL_AUTOD.txt',dest/'README.txt')
    validation=dict(version=target.name,physics=review['physics'],action_coverage=actions['physics'],arm_brain=arm,
                    rgb_feedback_enabled=False,hardware_approved=False,hardware_deployed=False,
                    hardware_accuracy_validated=False,robot_commands_sent=0,
                    behaviour_only_validation=True,localization_accuracy_accepted=False,
                    ready_for_unattended_operation=False,boot_behavior='idle_until_explicit_start',
                    review_videos=review['videos'],action_videos=actions['videos'],review_directory=str(a.review))
    (target/'VALIDATION.json').write_text(json.dumps(validation,indent=2),encoding='utf-8')
    (target/'third_party/autod-brain-adapter').mkdir()
    for name in ('Cargo.toml','Cargo.lock','build.rs','src/main.rs'):
        source=SOURCE/'native'/name;destination=target/'third_party/autod-brain-adapter'/name
        destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,destination)
    for name in ('tests-behaviour.txt','tests-no-rgb.txt','tests.txt','tests-native-brain.txt'):
        shutil.copy2(OUT/name,target/name)
    files=sorted(p for p in target.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (target/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in files),encoding='ascii')
    archive=target.with_suffix('.tar.gz')
    with tarfile.open(archive,'w:gz') as f:f.add(target,arcname=target.name)
    archive.with_suffix(archive.suffix+'.sha256').write_text(digest(archive)+'  '+archive.name+'\n')
    print(str(archive))


if __name__=='__main__':main()
