"""Shared skill contracts consumed by both execution backends and the 19601 inventory."""
from .modes import MODES
from .portable import CONTRACTS

# These methods have an executor on the common control page. Their public
# argument schemas and result contracts belong to the simulation planner.
SHARED_METHODS={'approach_object','find_object'}

# Key, unit and closed interval, or None for a parameterless call.
SKILLS={
    'find_object':('環視尋找指定物件，回報找到的影格與相機、ToF 定位，找不到時回報環視依據',None),
    'approach_object':('辨識並靠近指定物件，依機身前緣停距驗收後站穩或坐下',None),
    'system.status':('讀取目前 Duck 狀態',None),
    'depth.front_clearance':('讀取前方 ToF 淨距',None),
    'depth.target_range':('拍攝目前視野，以 VLM 辨識指定物件，再用配對 ToF 格子量到機身前緣的距離',('target','text',1,100)),
    'vision.observe':('拍攝目前視野',None),
    'vision.locate_visible':('以 VLM 辨識目前畫面中的物件',('target','text',1,100)),
    'native.head_yaw':('轉頭，正值向左，單位為手柄輸入',('yaw','number',-1,1)),
    'walk_forward':('依里程計短程直行，持續檢查前方淨空',('cm','number',5,40)),
    'turn_relative':('依里程計原地轉向，正值向左，單位為度',('degrees','number',-90,90)),
    'motion.sit':('以板端策略坐下，確認坐姿',None),
    'motion.stand':('從坐姿起立，確認站姿',None),
    'motion.roulade':('在已由操作者確認四周淨空的地面，使用手柄前翻一次，核對翻身和站穩',('count','integer',1,1)),
    'motion.tumble':('在已由操作者確認四周淨空的地面，使用手柄側翻一次，核對翻身和站穩',('count','integer',1,1)),
    'motion.kick_left':('做一次手柄左踢動作，完成後回到站姿',('count','integer',1,1)),
    'motion.kick_right':('做一次手柄右踢動作，完成後回到站姿',('count','integer',1,1)),
    'motion.ground_pick':('做一次低頭撿拾動作並回站，只驗收動作與姿態，沒有物件已拾起的證據',('count','integer',1,1)),
    'motion.soma_step':('運行一段原生 SOMA 踏步動作，等待策略交回站姿',('count','integer',1,1)),
    'motion.soma_bow':('運行一段原生 SOMA 彎腰動作，等待策略交回站姿',('count','integer',1,1)),
    'motion.seated_move':('從坐姿按指定方向移動指定秒數並收回坐姿。時間以實際坐移策略啟動起算；不提供指定公分或角度的驗收。',
                          (('direction','enum',('forward','back','left','right','turn_left','turn_right')),
                           ('seconds','number',.5,5))),
    'settle':('停步並確認站姿與零速度回報',None),
    'wait':('維持目前狀態',('seconds','number',.2,30)),
    'short_chirp':('送出短叫並記錄每聲回執',('count','integer',1,8)),
    'held_call':('沿用手柄長叫，取得按住回報並定時放開',('seconds','number',.5,8)),
    'motion.stop':('停止動作並核對零速度回報',None),
}
SKILLS.update({name:(label,None) for name,(label,schema) in CONTRACTS.items()})
READ_ONLY={'system.status','depth.front_clearance','depth.read','depth.target_range','vision.observe','vision.locate_visible'}
for _id,_label,_hi,_conditions in (
    ('motion.single_leg','單腳站立，依抬腳階段計時；原生策略提早落腳會回報，無法延長原生單次抬腳。',5,('duration','front_below','native_cycle')),
    ('vision.track_red_dot','追紅點，計時或觸發停止條件後交回控制。dot_lost 代表看見後連續失去至少 0.4 秒。',115,('duration','front_below','dot_lost')),
    ('navigation.cruise','自主巡航並避障，計時或觸發停止條件後交回控制。',295,('duration','front_below'))):
    SKILLS[_id]=(_label,(('seconds','number',.25 if _id=='motion.single_leg' else 1,_hi),('until','enum',_conditions)))

def fields(spec):
    if not spec:return ()
    return (spec,) if isinstance(spec[0],str) else spec

PORTABILITY_NOTES={
    'approach_object':'共用控制頁以相機與配對 ToF 接近視野中的立體物件。每段後重新辨識，步行與轉向沿用該平台淨空檢查。近距可能提前停車。最近實例環視與地面線請使用模擬工作台。',
    'depth.target_range':'一號機在靜止站姿配對 CSI 與 ToF，以實測頭部關節和一號機地面校正換算機身前緣。RGB 投影使用標稱外參，直尺讀值可另外驗收。',
    'native.enable':'8097 已有 RPC。實機關閉行走會回 home 並保持馬力，目前模擬的關閉會把伺服增益歸零，兩者的結果不同。',
    'native.init':'8097 已有 RPC。上電與初始化由板端非同步完成，現有模擬會直接啟用，缺少同義的完成回報。',
    'native.relax':'8097 已有 RPC。模擬能把伺服增益歸零，板端 RPC 回報已接受，尚待核對實際卸力與後續重新取得控制。',
    'motion.kick_left':'一號機有手柄指令。12 月 6 日一號機實測回覆 no policy configured for that skill，與保存的 kick_left=none 一致。',
    'motion.seated_move':'一號機有手柄坐移與回中紀錄。Isaac 尚未接齊六向坐移、啟動條件及回中保持坐姿。',
    'motion.kick_right':'已用一號機保存的右踢 ONNX 在 PhysX 驗證，可於需要時原地起身再交回控制。',
    'motion.soma_step':'使用 R23 原生排程及一號機 HD1910 馬達擬合，已驗證播放、關節變化與回站。',
    'motion.soma_bow':'使用 R23 彎腰策略及一號機 HD1910 馬達擬合，已驗證播放、關節變化與回站。',
    'motion.tumble':'使用一號機側翻策略與 IMU 落地交接，已驗證反轉、回站與下一步。',
    'native.do':'共用計畫用 action_name 指定具名動作，支援範圍見下方參數。',
    'audio.sing':'支援曲庫中的三首歌。2026-12-06 一號機已確認小蜜蜂的 played 回執及音檔長度 5 秒。',
    'depth.read':'2026-12-06 一號機已回傳 VL53L5CX 的 64 格原始距離、狀態、目標數、影格序號與時間。',
    'voice.sleep':'將語音服務交回待喚醒狀態。需控制機身的步驟排在休眠前。',
    'motion.mouth':'驗證嘴部控制輸出。模擬 USD 的嘴部沒有獨立的物理關節。',
    'native.mouth':'驗證嘴部控制輸出。模擬 USD 的嘴部沒有獨立的物理關節。',
}

def shared_inventory(native,isaac_capabilities):
    from .isaac import SUPPORTED
    from .devices import configured
    device_labels=[d['label'] for d in configured().values()]
    entries={k:{**v,'targets':(['Isaac Sim'] if k in isaac_capabilities else [])} for k,v in native.items()}
    for name,(desc,spec) in SKILLS.items():
        props={}
        for key,kind,*limits in fields(spec):
            if kind=='enum':props[key]=dict(type='string',enum=list(limits[0]))
            elif kind=='text':props[key]=dict(type='string',minLength=limits[0],maxLength=limits[1])
            else:props[key]=dict(type=kind,minimum=limits[0],maximum=limits[1])
        schema=dict(type='object',properties=props,required=list(props),additionalProperties=False)
        if name in CONTRACTS:schema=CONTRACTS[name][1]
        if name in SHARED_METHODS:
            from mission_methods import TASK_METHODS
            schema=TASK_METHODS[name]['parameters']
        if name in MODES:
            props['front_cm']=dict(type='number',minimum=5,maximum=150)
            schema['description']='front_below 需提供 front_cm；native_cycle 不提供 seconds。'
            if name=='motion.single_leg':schema['required']=['until']
        entry=entries.setdefault(name,dict(name=name,source='MicroDuck Agent Harness',description=desc))
        if name in native:entry['native_parameters']=native[name]['parameters']
        entry.update(parameters=schema,description=desc,targets=(['Isaac Sim'] if name in SUPPORTED or name in isaac_capabilities else [])+device_labels)
    from mission_methods import TASK_METHODS
    for name,method in TASK_METHODS.items():
        if name not in entries:
            entries[name]=dict(name=name,source='NOOA',description=method['description'],parameters=method['parameters'],targets=['Isaac Sim'])
    for name,note in PORTABILITY_NOTES.items():
        if name in entries:entries[name]['portability_note']=note
    return entries

