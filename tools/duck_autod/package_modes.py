"""Package dual display modes after no-map PhysX and mapped regression checks."""
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/duck_autod'
SOURCE=ROOT/'tools/duck_autod'


def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    run=Path('D:/CodexArtifacts/open_microduck/autod-isaac-20261117/unlocalized-v21-90s')
    physics=json.loads((run/'validation.json').read_text())
    assert physics['pass'] and physics['display_mode']=='unlocalized' and not physics['truth_xy_used_by_controller']
    hashes=json.loads((run/'run-source-hashes.json').read_text())
    for name,expected in hashes.items():
        p=Path(name) if Path(name).is_absolute() else ROOT/name
        assert digest(p)==expected,('Changed simulated source',name)
    mapped=json.loads((OUT/'mapped-parity-v21.json').read_text())
    assert mapped['passed'] and mapped['packets']>=4000
    arm=json.loads((OUT/'arm64/brain-validation.json').read_text())
    assert arm['passed'] and arm['modes']==['localized','unlocalized']
    assert digest(OUT/'arm64/duck-autod-brain')==arm['arm_sha256']
    logs=('tests-modes.txt','tests-v21.txt','tests-no-rgb-v21.txt','tests-behaviour-v21.txt')
    for name in logs:
        log=(OUT/name).read_text(encoding='utf-8-sig')
        assert '\nOK' in log and 'FAILED' not in log,name
    native=(OUT/'tests-native-brain-v21.txt').read_text(encoding='utf-8-sig')
    assert '36 passed; 0 failed' in native
    target=OUT/'duck-autod-v2.1-dual-mode'
    if target.exists():raise RuntimeError('Package already exists')
    shutil.copytree(OUT/'duck-autod-v2-personality-review',target)
    dest=target/'tools/duck_autod'
    for name in ('service.py','full_service.py','behaviour.py','cleanup.py','index.html','FULL_AUTOD.txt'):
        shutil.copy2(SOURCE/name,dest/name)
    shutil.copy2(SOURCE/'FULL_AUTOD.txt',dest/'README.txt')
    shutil.copy2(OUT/'arm64/duck-autod-brain',dest/'duck-autod-brain')
    for name in logs+('tests-native-brain-v21.txt',):shutil.copy2(OUT/name,target/name)
    for name in ('Cargo.toml','Cargo.lock','build.rs','src/main.rs'):
        shutil.copy2(SOURCE/'native'/name,target/'third_party/autod-brain-adapter'/name)
    evidence=dict(version=target.name,default_mode='unlocalized',modes=['unlocalized','localized'],
        mode_switch_requires_idle=True,localized_fallback=False,rgb_feedback_enabled=False,
        unlocalized_physics=physics,mapped_regression=mapped,arm_execution=arm,
        baseline_validation=json.loads((target/'VALIDATION.json').read_text()),
        hardware_motion_tested=False,hardware_start_requests_sent=0,boot_behavior='idle_until_explicit_start',
        navigation_accuracy_accepted=False,localization_required_only_for='localized')
    (target/'VALIDATION.json').write_text(json.dumps(evidence,indent=2))
    paths=sorted(p for p in target.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (target/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in paths),encoding='ascii')
    archive=target.parent/(target.name+'.tar.gz')
    with tarfile.open(archive,'w:gz') as t:t.add(target,arcname=target.name)
    archive.with_suffix(archive.suffix+'.sha256').write_text(digest(archive)+'  '+archive.name+'\n')
    print(str(archive))


if __name__=='__main__':main()
