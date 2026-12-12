"""Package the sensor-driven demo without claiming old strict-map evidence."""
import hashlib
import json
from pathlib import Path
import shutil
import tarfile

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/duck_autod'
SOURCE=ROOT/'tools/duck_autod'
RUN=Path('D:/CodexArtifacts/open_microduck/autod-isaac-20261117/localized-v22-sensor-90s')

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    physics=json.loads((RUN/'validation.json').read_text())
    assert physics['pass'] and physics['display_mode']=='localized'
    assert physics['map_clearance_required'] is False
    assert not physics['truth_xy_used_by_controller'] and physics['seconds']>=89
    for name,expected in json.loads((RUN/'run-source-hashes.json').read_text()).items():
        p=Path(name) if Path(name).is_absolute() else ROOT/name
        assert digest(p)==expected,('Changed simulated source',name)
    baseline=OUT/'duck-autod-v2.1-dual-mode'
    # Native binary and source are unchanged from the validated host/ARM build.
    arm=json.loads((OUT/'arm64/brain-validation.json').read_text())
    assert arm['passed'] and digest(OUT/'arm64/duck-autod-brain')==arm['arm_sha256']
    for name in ('Cargo.toml','Cargo.lock','build.rs','src/main.rs'):
        assert digest(SOURCE/'native'/name)==digest(baseline/'third_party/autod-brain-adapter'/name)
    logs=('tests-sensor-v22.txt','tests-supervisor-v22.txt')
    for name in logs:
        log=(OUT/name).read_text(encoding='utf-8-sig')
        assert '\nOK' in log and 'FAILED' not in log,name
    target=OUT/'duck-autod-v2.2-sensor-demo'
    if target.exists():raise RuntimeError('Package already exists')
    shutil.copytree(baseline,target)
    dest=target/'tools/duck_autod'
    names=('service.py','full_service.py','behaviour.py','cleanup.py','index.html','FULL_AUTOD.txt')
    for name in names:shutil.copy2(SOURCE/name,dest/name)
    shutil.copy2(SOURCE/'FULL_AUTOD.txt',dest/'README.txt')
    for name in logs:shutil.copy2(OUT/name,target/name)
    evidence=dict(version=target.name,default_mode='unlocalized',modes=['unlocalized','localized'],
        map_clearance_required=False,map_role='coordinates and preferred goals only',
        tof_match_max_age_s=None,map_pose_must_be_valid=True,rgb_feedback_enabled=False,
        localized_physics=physics,arm_execution=arm,
        physics_description_note='shared_control text retains the historical strict Grid label; map_clearance_required=false records the actual sensor-demo setting',
        baseline_validation=json.loads((baseline/'VALIDATION.json').read_text()),
        tests=dict(targeted=25,supervisor=14),hardware_motion_tested=False,hardware_start_requests_sent=0,
        boot_behavior='idle_until_explicit_start',navigation_accuracy_accepted=False,
        source_hashes={name:digest(SOURCE/name) for name in names})
    (target/'VALIDATION.json').write_text(json.dumps(evidence,indent=2))
    paths=sorted(p for p in target.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (target/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in paths),encoding='ascii')
    archive=target.parent/(target.name+'.tar.gz')
    with tarfile.open(archive,'w:gz') as t:t.add(target,arcname=target.name)
    archive.with_suffix(archive.suffix+'.sha256').write_text(digest(archive)+'  '+archive.name+'\n')
    print(archive)

if __name__=='__main__':main()
