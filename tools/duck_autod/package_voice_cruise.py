"""Freeze the reviewed candidate and validation; never contact/start a robot."""
import hashlib
import json
from pathlib import Path
import tarfile
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'output/duck_autod/voice-cruise'
RUNTIME=[
    *('tools/duck_autod/'+n for n in ('full_service.py','gamepad_control.py',
        'avoidance.py','demo_safety.py','behaviour.py','index.html')),
    *('tools/radxa_media/'+n for n in ('autod_voice.py','board_voice_agent.py',
        'app.py','voice_hub.py','motion_client.py')),
    'tools/duck_web_voice/camera_cloud.py',
]
SUPPORT=[
    *('tools/radxa_media/'+n for n in ('test_autod_voice.py','test_voice_hub.py',
        'test_voice_backup.py','VOICE-HUB.md','deploy_motion.py',
        'deploy_forward_assist.py','deploy_obstacle.py','deploy_quantities.py')),
    'tools/duck_autod/test_gamepad_control.py','tools/duck_autod/deploy_early_turn.py',
    'tools/duck_autod/package_voice_cruise.py',
]

def main():
    report=OUT/'validation.xml'
    cases=list(ET.parse(report).getroot().iter('testcase'))
    assert cases and not any(case.find(tag) is not None for case in cases for tag in ('failure','error','skipped'))
    hashes={}
    for name in RUNTIME+SUPPORT:
        data=(ROOT/name).read_bytes()
        if name.endswith('.py'):compile(data,name,'exec')
        hashes[name]=hashlib.sha256(data).hexdigest()
    manifest=dict(status='pending_robot_power_on',target='Duck 2',deployed=False,
        feature='voice-cruise-v1',same_as_double_b=True,seconds=120,mode='unlocalized',
        showcase=True,manual_takeover=True,gamepad_required=False,
        tested='Local loopback Hub and gateway, mocked robot I/O, control/avoidance regressions',
        test_cases_passed=len(cases),physical_voice_tested=False,physics_sim_tested=False,
        validation_sha256=hashlib.sha256(report.read_bytes()).hexdigest(),
        includes_pending_early_turn_v332=True,baseline_refresh_required=True,
        runtime_files=RUNTIME,sha256=hashes,
        deployment_notes=[
            'Read current service units and live files before merging. Do not overwrite unrelated voice updates.',
            'Autod service needs full_service/gamepad_control; early-turn installer includes both but is not a voice-service installer.',
            'Board agent needs board_voice_agent and autod_voice in its actual runtime directory.',
            'Conversation runtime needs app, voice_hub, motion_client, autod_voice and duck_web_voice/camera_cloud.',
            'Preserve existing model/ONNX, native controller, configuration, and other pending voice dependencies.',
            'Update only while idle; inspect effective Hub tools for duck_autod after reconnect.',
            'Verify autod_voice_supported in status AND lease before physical testing. No automatic movement on installation.',
        ])
    path=OUT/'pending-deployment.json'
    path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    archive=OUT/'duck2-voice-cruise-candidate.tar.gz'
    with tarfile.open(archive,'w:gz') as bundle:
        for name in RUNTIME+SUPPORT:bundle.add(ROOT/name,arcname=name)
        bundle.add(path,arcname='pending-deployment.json')
        bundle.add(report,arcname='validation.xml')
    with tarfile.open(archive) as bundle:
        for name,digest in hashes.items():
            assert hashlib.sha256(bundle.extractfile(name).read()).hexdigest()==digest
    print(json.dumps(dict(package=str(archive),test_cases_passed=len(cases),deployed=False)))

if __name__=='__main__':main()
