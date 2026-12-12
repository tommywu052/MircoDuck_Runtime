"""Package operator-authorized field validation, retaining failed simulation evidence."""
import hashlib,json,shutil,tarfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'output/duck_autod';SRC=ROOT/'tools/duck_autod'
RUN=Path('D:/CodexArtifacts/open_microduck/autod-isaac-20261117')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    for log in ('tests-complete-v23.txt','tests-supervisor-v23.txt'):
        text=(OUT/log).read_text(encoding='utf-8-sig');assert '\nOK' in text and 'FAILED' not in text
    arm=json.loads((OUT/'arm64/brain-validation.json').read_text());assert arm['passed'] and digest(OUT/'arm64/duck-autod-brain')==arm['arm_sha256']
    core=json.loads((OUT/'arm64/validation.json').read_text());assert core['passed']
    skills={}
    for name,run in [('sit','skills-v23-sit-workflow'),('pick','skills-v23-pick'),('roll','skills-v23-roll')]:
        evidence=json.loads((RUN/run/'validation.json').read_text());assert evidence['pass']
        skills[name]=dict(passed=True,scope='isolated approximate PhysX rehearsal only',run=str(RUN/run),evidence=evidence,hardware_verified=False)
    target=OUT/'duck-autod-v2.3-complete-field';assert not target.exists()
    shutil.copytree(OUT/'duck-autod-v2.2-sensor-demo',target)
    dest=target/'tools/duck_autod'
    names=['service.py','full_service.py','behaviour.py','native_actions.py','known_obstacles.py','demo_safety.py','index.html','FULL_AUTOD.txt']
    for name in names:shutil.copy2(SRC/name,dest/name)
    shutil.copy2(SRC/'FULL_AUTOD.txt',dest/'README.txt')
    shutil.copy2(OUT/'arm64/duck-autod-brain',dest/'duck-autod-brain')
    nav=target/'tools/duck_map_navigation'
    shutil.copy2(OUT/'arm64/duck-official-core',nav/'duck-official-core')
    shutil.copy2(ROOT/'tools/duck_map_navigation/official_navigation.py',nav/'official_navigation.py')
    manifest=dict(skills=skills,continuous_sequence_passed=False,
        operator_authorized_field_validation=True,
        operator_note='User accepts simulated failures and existing getup recovery; requests urgent deployment for supervised testing.',
        recovery='Wait for existing native getup; do not claim getup availability was verified',
        roll_requirement='positive fresh floor returns across 36 cm corridor reaching 50 cm beyond model front, no confirmed nonfloor hit',
        failures=[json.loads((RUN/n/'validation.json').read_text()) for n in ['skills-v23-sequence','skills-v23-sequence-five-second-sit','skills-v23-pick-sit-roll']])
    (dest/'SKILLS_VALIDATION.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    for name in ('Cargo.toml','Cargo.lock','build.rs','src/main.rs'):
        p=target/'third_party/autod-brain-adapter'/name;p.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(SRC/'native'/name,p)
    changed=target/'third_party/v23-integration';changed.mkdir(parents=True)
    for name,p in [('obstacle.rs',ROOT/'tools/duck_map_navigation/upstream/autod__src__obstacle.rs'),('core-main.rs',ROOT/'tools/duck_map_navigation/official_core/src/main.rs')]:shutil.copy2(p,changed/name)
    for name in ('tests-complete-v23.txt','tests-supervisor-v23.txt','tests-obstacle-core-v23.txt','tests-native-brain-v23.txt'):shutil.copy2(OUT/name,target/name)
    validation=dict(version=target.name,operator_authorized_field_validation=True,continuous_sequence_passed=False,
        skills=manifest,default_mode='unlocalized',rgb_feedback_enabled=False,
        localized_map_policy='known obstacles block; unknown allowed',forward_stop_m=.15,roll_floor_m=.50,
        tests=dict(python=56,native_brain=37),arm_brain=arm,arm_core=core,
        prior_90s_physics=json.loads((RUN/'obstacle-v23-furniture-90s/validation.json').read_text()),
        physics_scope_note='Prior 90s run used 25cm stop. Final 15cm/turn, head sounds, floor50cm and recovery changes have unit/parity checks, not a repeated complete PhysX pass.',
        boot_behavior='idle_until_explicit_start',hardware_motion_tested=False,
        source_hashes={n:digest(SRC/n) for n in names})
    (target/'VALIDATION.json').write_text(json.dumps(validation,indent=2),encoding='utf-8')
    paths=sorted(p for p in target.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (target/'SHA256SUMS').write_text(''.join(digest(p)+'  '+p.relative_to(target).as_posix()+'\n' for p in paths),encoding='ascii')
    archive=target.parent/(target.name+'.tar.gz')
    with tarfile.open(archive,'w:gz') as t:t.add(target,arcname=target.name)
    archive.with_suffix(archive.suffix+'.sha256').write_text(digest(archive)+'  '+archive.name+'\n')
    print(archive)
if __name__=='__main__':main()
