"""Run the registered capability matrix against an already running Isaac bridge.

This is explicit test coverage, not an agent planner. It never accepts a robot
address and never constructs a hardware adapter. Failed/missing cases remain
failed in the report; API acknowledgements are not physical acceptance.
"""
import argparse
import asyncio
import json
from pathlib import Path
import time
from ooa_bridge import IsaacBridge
from ooa_capabilities import MicroDuckCapabilities, catalog, source_hashes


CASES=[
 ('system.status',{}),('motion.stop',{}),
 ('motion.look',{'direction':'left','duration_s':1.2}),
 ('motion.nod',{'duration_s':1.2}),('motion.shake',{'duration_s':1.2}),
 ('motion.tilt',{'direction':'both','duration_s':1.2}),('motion.mouth',{'duration_s':1.2}),
 ('motion.move',{'direction':'turn_right','degrees':20}),
 ('motion.velocity_pulse',{'vx':.08,'vy':0.,'vyaw':0.,'duration_s':.2}),
 ('motion.sit',{}),('motion.stand',{}),('motion.pick',{}),('motion.roulade',{}),
 ('audio.sound',{'sound':'chirp'}),('audio.sing',{'song':'little_bee'}),
 ('native.stop',{}),('native.health',{}),('native.init',{}),
 ('native.enable',{'on':True,'toggle':False}),
 ('native.head',{'neck_pitch':0.,'head_pitch':0.,'head_yaw':.15,'head_roll':0.}),
 ('native.mouth',{'open':.5}),('native.sound',{'tag':'chirp'}),
 ('native.pose',{'z':-.01,'roll':.08,'pitch':.08,'active':True}),
 ('native.move',{'vx':0.,'vy':0.,'vyaw':.15}),('native.do',{'skill':'ground_pick'}),
 ('vision.observe',{'view':'front'}),('depth.read',{}),
 ('depth.target_range',{'frame_id':-1,'box':[.1,.1,.9,.9]}),
 ('obstacle.set_mode',{'mode':'assist'}),('obstacle.set_mode',{'mode':'monitor'}),
 ('navigation.cruise',{'mode':'start'}),('navigation.cruise',{'mode':'stop'}),
 ('voice.sleep',{}),('native.relax',{})]

# Parameter variants are distinct physical/function checks, not extra tools.
CASES[-1:-1]=[
 ('vision.observe',{'view':v}) for v in ('left','right','up','down','around','current')]
CASES[-1:-1]=[
 ('motion.move',{'direction':d,'steps':1}) for d in ('forward','backward','left','right','turn_left')]
CASES[-1:-1]=[('native.do',{'skill':s}) for s in ('sit_toggle','sit_toggle','roulade','kick_left','kick_right')]
CASES[-1:-1]=[('audio.sing',{'song':'generated','title':'Test scale',
    'melody':[dict(midi=m,duration_ms=500) for m in (60,62,64,65,67,65,64,60)]})]


async def run(directory,output):
    backend=IsaacBridge(directory);tools=MicroDuckCapabilities(backend)
    if not backend.status().get('ready'):raise RuntimeError('Isaac is not ready')
    report=dict(started_at=time.time(),backend=backend.status(),source_hashes=source_hashes(),
                hardware_enabled=False,robot_commands_sent=0,cases=[],all_registered_tested=False,
                all_physics_passed=False,hardware_test_ready=False,expected_cases=len(CASES),
                fixture_policy='Independent cases reset explicitly; sit→stand and image→depth remain chained. No resets inside agent tasks.')
    frame=None;previous=None
    for index,(name,original) in enumerate(CASES):
        args=dict(original)
        reset=(name.startswith(('motion.','native.')) and name!='motion.stand') or name=='vision.observe' or (name=='navigation.cruise' and args['mode']=='start')
        if name=='native.do' and args.get('skill')=='sit_toggle' and previous==('native.do',{'skill':'sit_toggle'}):reset=False
        fixture=None
        if name=='depth.target_range':args['frame_id']=frame or -1
        try:
            if reset:fixture=await backend.request('reset_fixture')
            receipt=await tools.call(name,args) if fixture is None or fixture.get('ok') else dict(ok=False,state='fixture_failed',error='Independent fixture failed to settle')
            if name=='vision.observe' and receipt.get('ok'):frame=receipt['frame_id']
        except Exception as error:receipt=dict(ok=False,error=str(error))
        level=receipt.get('validation_level','physics' if receipt.get('evidence',{}).get('outputs',0)>0 else 'functional')
        if name in ('motion.mouth','native.mouth','voice.sleep'):level='command_contract'
        report['cases'].append(dict(name=name,arguments=args,receipt=receipt,
                                    passed=bool(receipt.get('ok')),validation_level=level,
                                    fixture_reset=fixture,fixture_ready=fixture is None or bool(fixture.get('ok'))))
        seen={c['name'] for c in report['cases']}
        report['all_registered_tested']=seen>=set(catalog())
        report['missing_cases']=sorted(set(catalog())-seen)
        report['failed_cases']=[c['name'] for c in report['cases'] if not c['passed']]
        report['unavailable_cases']=[dict(name=c['name'],arguments=c['arguments'],reason=c['receipt'].get('error'))
            for c in report['cases'] if c['receipt'].get('state')=='backend_unavailable']
        report['execution_failures']=[dict(name=c['name'],arguments=c['arguments'],receipt=c['receipt'])
            for c in report['cases'] if not c['passed'] and c['receipt'].get('state')!='backend_unavailable']
        report['unmodeled']=['mouth physical joint','speaker/acoustic output','hardware RGB/ToF extrinsics',
                             'kick_left/kick_right saved policies','real actuator model']
        report['finished_at']=time.time()
        report['completed']=len(report['cases'])==len(CASES)
        report['passed_cases']=sum(c['passed'] for c in report['cases'])
        path=Path(output);path.parent.mkdir(parents=True,exist_ok=True)
        temp=path.with_suffix('.tmp');temp.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8')
        for attempt in range(100):
            try:temp.replace(path);break
            except PermissionError:
                if attempt==99:raise
                time.sleep(.01)
        print(name, 'PASS' if receipt.get('ok') else 'FAIL',level,flush=True)
        previous=(name,original)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bridge',required=True);p.add_argument('--out',required=True)
    a=p.parse_args();r=asyncio.run(run(a.bridge,a.out))
    print(json.dumps({k:r[k] for k in ('all_registered_tested','failed_cases','hardware_test_ready')}))
