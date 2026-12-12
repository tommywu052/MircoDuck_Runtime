"""Compile finite plans over the shared MicroDuck skill contracts."""
import asyncio
import json
import re
import time
import uuid
from types import SimpleNamespace
import unicodedata
from urllib.request import Request, urlopen
from .preflight import finite
from .modes import MODES
from . import portable

from .registry import SKILLS,READ_ONLY,SHARED_METHODS,fields

EXAMPLES={
    '量前方中央地上紙箱到機身前緣的距離':[{'skill':'depth.target_range','target':'前方中央地上的紙箱'}],
    '單腳站立一次，落腳站穩後短叫一聲':[{'skill':'motion.single_leg','until':'native_cycle'},{'skill':'short_chirp','count':1}],
    '追紅點最多 12 秒，紅點消失就停下，然後短叫一聲':[{'skill':'vision.track_red_dot','seconds':12,'until':'dot_lost'},{'skill':'short_chirp','count':1}],
    '自主巡航最多 20 秒，前方 30 公分以內就停下，然後坐下':[{'skill':'navigation.cruise','seconds':20,'until':'front_below','front_cm':30},{'skill':'motion.sit'}],
    '讀取前方淨距，拍一張照片': [{'skill':'depth.front_clearance'},{'skill':'vision.observe'}],
    '看目前畫面有沒有黃色手提包': [{'skill':'vision.locate_visible','target':'黃色手提包'}],
    '前進 10 公分，停穩後短叫兩聲': [{'skill':'walk_forward','cm':10},{'skill':'settle'},{'skill':'short_chirp','count':2}],
    '坐下 3 秒後起立': [{'skill':'motion.sit'},{'skill':'wait','seconds':3},{'skill':'motion.stand'}],
    '前進 40 公分，左轉 30 度，再前進 20 公分，停穩後坐下': [
        {'skill':'walk_forward','cm':40},{'skill':'turn_relative','degrees':30},
        {'skill':'walk_forward','cm':20},{'skill':'settle'},{'skill':'motion.sit'}],
    '坐下，坐著向左移動 2 秒，保持坐姿': [
        {'skill':'motion.sit'},{'skill':'motion.seated_move','direction':'left','seconds':2}],
    '在已確認淨空的地方側翻一次，站穩後短叫一聲': [
        {'skill':'motion.tumble','count':1},{'skill':'short_chirp','count':1}],
}

def verify_handoff(steps):
    if any(s['skill']=='voice.sleep' and any(t['skill'] not in READ_ONLY for t in steps[i+1:])
           for i,s in enumerate(steps)):
        raise ValueError('語音待喚醒會交回控制，請將動作安排在語音休眠之前')
    return steps

def validate(steps):
    if not isinstance(steps,list) or not 1<=len(steps)<=16:raise ValueError('需要 1～16 個已登錄步驟')
    for step in steps:
        if not isinstance(step,dict) or not isinstance(step.get('skill'),str):raise ValueError('任務步驟缺少技能名稱')
        if step['skill'] in SHARED_METHODS or step['skill'] not in SKILLS:
            from jsonschema import validate as validate_schema,ValidationError
            from mission_methods import TASK_METHODS
            if step['skill'] not in TASK_METHODS:
                from skill_sequence import bind
                bind([step],[],{})
                continue
            try:validate_schema({k:v for k,v in step.items() if k!='skill'},TASK_METHODS[step['skill']]['parameters'])
            except ValidationError as exc:raise ValueError(exc.message) from exc
            continue
        if step['skill'] in portable.CONTRACTS:
            portable.validate(step['skill'],{k:v for k,v in step.items() if k!='skill'})
            continue
        params=fields(SKILLS[step['skill']][1])
        if step['skill'] in MODES:
            if step.get('until')=='native_cycle':params=tuple(f for f in params if f[0]!='seconds')
            if step.get('until')=='front_below':params=(*params,('front_cm','number',5,150))
        if set(step)!={'skill',*(f[0] for f in params)}:raise ValueError('技能參數有誤')
        for key,kind,*limits in params:
            x=step[key]
            if kind=='enum':ok=isinstance(x,str) and x in limits[0]
            elif kind=='text':ok=isinstance(x,str) and limits[0]<=len(x.strip())<=limits[1]
            else:ok=finite(x) and limits[0]<=x<=limits[1] and (kind!='integer' or type(x) is int)
            if not ok:raise ValueError('參數超出技能範圍 '+key)
    return verify_handoff(steps)


class PlannerClient:
    def __init__(self,hub,model):
        self.hub,self.selected=hub,model
        self.calls=[]
        self.timings=[]

    async def acall(self,messages,max_tokens):
        selected=self.hub.select(self.selected)
        cfg=self.hub.config
        req=Request(cfg.api_base+'/chat/completions',data=json.dumps(dict(model=selected,
            messages=messages,max_tokens=max_tokens)).encode(),headers={'Authorization':'Bearer '+cfg.api_key,'Content-Type':'application/json'})
        start=time.time()
        with urlopen(req,timeout=45) as response:reply=json.load(response)
        self.calls.append(reply.get('model') or selected)
        self.timings.append(dict(id=uuid.uuid4().hex,requested_model=selected,model=self.calls[-1],wall=start,elapsed_s=time.time()-start))
        return SimpleNamespace(parts=[SimpleNamespace(text=reply['choices'][0]['message']['content'])])


def make_plan(prompt,hub,model=None,memory=None):
    if not isinstance(prompt,str) or not 1<=len(prompt.strip())<=1200:raise ValueError('請輸入任務，最多 1200 字')
    text=unicodedata.normalize('NFKC',prompt).strip().rstrip('。')
    for example,steps in EXAMPLES.items():
        if text==unicodedata.normalize('NFKC',example):
            return dict(steps=validate(steps),source='已登錄組合',model=None)
    sit=re.fullmatch(r'坐下\s*(\d+(?:\.\d+)?)\s*秒(?:後|再)起立',text)
    if sit:return dict(steps=validate([{'skill':'motion.sit'},{'skill':'wait','seconds':float(sit[1])},{'skill':'motion.stand'}]),source='參數化技能',model=None)
    from skill_sequence import compose,slots,planning_catalog
    instructions='''Compile the whole request using ONLY the supplied shared robot skills and units. Return JSON
    {"actions":[{"skill":"name",...flat fields}],"interpretation":""}. Use every provided $n quantity
    placeholder in its corresponding argument. For conditional actions use when:{step:earlier 1-based index,
    outcome:declared outcome}. If any clause cannot be fulfilled return {"unsupported":"具體原因"}.
    Never add movement or silently drop requirements. vision.locate_visible checks only the current image.
    Steps execute in order only on success; a physical failure stops the plan. "After standing steadily"
    can follow a successful roll directly. For explicit if-clauses use the declared outcome strings.
    depth.front_clearance cannot measure a named target or assess all-around clearance.
    Roll and tumble do not inspect all-around clearance or autonomously retry. Chirps have controller receipts only.'''
    specs={}
    for name,(label,field) in SKILLS.items():
        specs[name]=dict(description=label,parameters={f[0]:list(f[1:]) for f in fields(field)})
    for name in MODES:
        specs[name]['parameters']['front_cm']='required only for front_below, range 5..150 cm'
        specs[name]['outcomes']=[*SKILLS[name][1][1][2],'step_button']
    instructions+=' For native_cycle omit seconds. All other ongoing modes require seconds as the duration or upper bound. For a single native leg cycle use native_cycle. Never split an ongoing stop condition into a later observation.'
    specs['vision.locate_visible']['outcomes']=['found','not_found']
    for name,(label,schema) in portable.CONTRACTS.items():
        specs[name]=dict(description=label,parameters=schema['properties'],required=schema['required'])
    for name in ('motion.roulade','motion.tumble','settle','motion.stand','motion.kick_left','motion.kick_right',
                 'motion.ground_pick','motion.soma_step','motion.soma_bow'):
        specs[name]['outcomes']=['standing']
    specs['motion.sit']['outcomes']=['seated']
    published,_=planning_catalog([])
    from mission_methods import TASK_METHODS
    for name,spec in published.items():
        if name not in specs or name in TASK_METHODS:specs[name]=spec
    instructions+=' Use approach_object for finding and approaching a specified visible physical object; it includes detection, ranging and settling. Separate a later song as audio.sing. Never approximate an object-relative standoff with a fixed walk_forward distance.'
    specs['motion.seated_move']['outcomes']=['seated']
    instructions+=' A completed skill also hands back control on a step-button stop. Then/再/然後/接著 are unconditional transitions, including when the preceding mode has its own stop condition. Add when only if the user explicitly restricts the following action to a particular outcome.'
    explicit_branch=bool(re.search(r'若|如果|才|就|僅|只有|否則|當|的话|的話|條件|成功|失敗|\b(?:if|only|unless|otherwise|when)\b',text,re.I))
    profile=dict(namespace='microduck-shared-v4',catalog=specs,validate=validate,instructions=instructions,max_actions=16,allow_result_guards=explicit_branch,mode_skills=MODES)
    events=[]
    client=PlannerClient(hub,model)
    plan=asyncio.run(compose(prompt,[],client,memory,lambda name,**fields:events.append(dict(event=name,**fields)),False,profile))
    if not plan:
        reason=next((e['reason'] for e in reversed(events) if e.get('reason')),'共用技能無法完成整項任務')
        _,values=slots(prompt)
        raise ValueError(re.sub(r'\$n\d+',lambda m:str(values.get(m[0],m[0])),str(reason)))
    return dict(steps=verify_handoff(plan['sequence']),source='Hub 規劃與核對' if client.calls else '重用共用計畫',
                model=client.calls[-1] if client.calls else None,model_calls=len(client.calls),planning_events=events,
                planner_calls=client.timings,planner_wait_s=sum(c['elapsed_s'] for c in client.timings))


def catalog():
    from mobile_remote import SKILLS as pad_skills
    deferred={'roulade':'翻滾','tumble':'側翻','ground_pick':'低頭撿拾','kick_left':'左踢','kick_right':'右踢',
              'soma_step':'SOMA 踏步','soma_bow':'SOMA 彎腰'}
    manual=[deferred.get(s,s) for s in sorted(pad_skills) if s!='sit_toggle' and 'motion.'+s not in SKILLS]
    return dict(skills={k:v[0] for k,v in SKILLS.items()},examples=list(EXAMPLES),
                manual=manual+['卸力／接管手動'])

