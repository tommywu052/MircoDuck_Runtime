"""Execute the same saved plans against an idle Isaac bridge and a loopback 8097 surrogate."""
import argparse
import asyncio
from contextlib import AsyncExitStack
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tools/duck_web_voice'))
sys.path.insert(0,str(ROOT/'tools/radxa_media'))

def step(name,**params):return dict(skill=name,**params)
PLANS={
    'head':[step('native.health'),step('native.head',neck_pitch=0.,head_pitch=0.,head_yaw=.3,head_roll=0.),
            step('native.head',neck_pitch=0.,head_pitch=0.,head_yaw=0.,head_roll=0.),step('motion.look',direction='left'),
            step('motion.nod',count=1),step('motion.shake',count=1),step('motion.tilt',direction='right')],
    'mouth':[step('native.mouth',open=.35),step('native.mouth',open=0.),step('motion.mouth',amount=.6)],
    'sensors':[step('depth.read'),step('obstacle.set_mode',mode='assist'),step('obstacle.set_mode',mode='monitor')],
    'audio':[step('audio.sound',sound='greet'),step('audio.sing',song='little_bee'),step('native.sound',tag='chirp'),step('voice.sleep')],
    'travel':[step('native.move',vx=.25,vy=0.,vyaw=0.),step('motion.velocity_pulse',vx=.25,vy=0.,vyaw=0.,duration_s=.8),
              step('motion.move',direction='forward',duration_s=1.),step('native.stop')],
    'pose':[step('native.pose',z=-.008,roll=0.,pitch=.04,active=True),step('settle')],
    'pick':[step('motion.pick'),step('native.do',action_name='ground_pick')],
    'kick':[step('motion.kick_right',count=1),step('short_chirp',count=1)],
    'soma_step':[step('motion.soma_step',count=1),step('short_chirp',count=1)],
    'soma_bow':[step('motion.soma_bow',count=1),step('short_chirp',count=1)],
    'tumble':[step('motion.tumble',count=1),step('short_chirp',count=1)]
}

async def main(args):
    if not args.bridge.is_dir():raise ValueError('Missing Isaac bridge')
    from duck1_harness.test_field import AdapterTest
    from duck1_harness.plan import validate
    from duck1_harness.operator import Duck1Operator
    fixture=AdapterTest()
    async with AsyncExitStack() as cleanup:
        await fixture.asyncSetUp()
        cleanup.callback(fixture.dir.cleanup)
        cleanup.push_async_callback(fixture.server.close)
        cleanup.push_async_callback(fixture.http.close)
        root=args.output.resolve();root.mkdir(parents=True,exist_ok=True)
        ops={target:Duck1Operator(root/target,None,base=fixture.base,sim_bridge=args.bridge) for target in ('isaac','offline-8097')}
        async def run(target,steps,digest,title):
            op=ops[target]
            op.previewed['audit']=(time.monotonic(),dict(prompt=title,steps=steps,plan_sha256=digest,
                verification_environment=target,physical_robot_connected=False))
            job=op.start('audit',target='isaac' if target=='isaac' else 'duck1',scene='watch_warehouse_fig8')
            while op.active:
                op.signal(job['id'],False)
                await asyncio.sleep(.15)
            j=op.info()['job']
            return dict(id=j['id'],state=j['state'],elapsed_s=j['elapsed_s'],steps=j['steps'],plan_sha256=j['plan_sha256'],
                completed=[e['skill'] for e in j['events'] if e['phase']=='回報'],
                reason=next((e.get('reason') for e in reversed(j['events']) if e.get('reason')),None),
                result=str(Path(target)/job['id']/'result.json'))
        report_file=root/'comparison.json'
        results=json.loads(report_file.read_text(encoding='utf8')) if report_file.exists() else {}
        plans=PLANS.copy()
        if args.preview:
            plans['ui_plan']=json.loads(args.preview.read_text(encoding='utf-8-sig'))['steps']
        for title,steps in plans.items():
            if args.only and title not in args.only:continue
            validate(steps)
            digest=hashlib.sha256(json.dumps(steps,sort_keys=True,separators=(',',':')).encode()).hexdigest()
            a,b=await asyncio.gather(*(run(target,steps,digest,title) for target in ops))
            if a['steps']!=b['steps']:raise AssertionError('Plans differ')
            results[title]=dict(isaac=a,offline_8097=b)
            report_file.write_text(json.dumps(results,indent=2,ensure_ascii=False),encoding='utf8')
            print(title,a['state'],a['reason'],b['state'],b['reason'],flush=True)
        return all(d['state']=='執行完成' for pair in results.values() for d in pair.values())

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--mission',type=Path,required=True)
    parser.add_argument('--bridge',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--preview',type=Path,help='Saved JSON from the 19601 shared planner')
    parser.add_argument('--only',nargs='+',choices=[*PLANS,'ui_plan'])
    args=parser.parse_args();sys.path.insert(0,str(args.mission.resolve()))
    sys.exit(0 if asyncio.run(main(args)) else 1)
