"""Supervise finite physical modes and prove handoff before advancing the plan."""
import asyncio
import time
from .preflight import finite

MODES={'motion.single_leg','vision.track_red_dot','navigation.cruise'}


def standing(duck,s):
    gravity=s.get('safety',{}).get('gravity') or []
    return (s['policy']=='stand' and duck.quiet(s) and duck.steady_imu(s)
            and len(gravity)==3 and finite(gravity[2]) and gravity[2]<-.94)


async def stop_condition(duck,step,finish):
    if finish():return 'step_button',None
    if step['until']=='front_below':
        status=await duck.check()
        gap=status['front_cm']
        if gap is None:raise ValueError('前方 ToF 回波過期，無法判定停止條件')
        if gap<=step['front_cm']:return 'front_below',gap
    return None,None


async def flamingo(duck, step, finish, emit):
    await duck.wait_for(lambda s:standing(duck,s))
    async def endpoint(body=None):
        async with duck.http.request('GET' if body is None else 'POST',duck.base+'/api/flamingo',
                headers={'X-Duck-Mobile':'1'},json=body,allow_redirects=False,timeout=15) as r:
            if r.status!=200:raise ValueError('單腳站立服務：'+(await r.text())[:160])
            return await r.json()
    ready=await endpoint()
    if ready.get('ready') is not True or ready.get('active') is not False:raise ValueError('單腳策略或板端紀錄器尚未就緒')
    await duck.check(control=True)
    op='start_catch' if 'catch' in str(ready.get('skill','')) else 'toggle'
    # A cancellation during startup must still await its receipt, then lower.
    starting=asyncio.create_task(endpoint({'operation':op}))
    started=False
    try:
        try:ack=await asyncio.shield(starting)
        finally:
            ack=await starting
            started=ack.get('ok') is True
        if not started:raise ValueError('單腳策略未接受')
        emit('板端開始',operation=op)
        deadline=time.monotonic()+15
        raised=lower=side=reason=gap=None
        while time.monotonic()<deadline:
            s=duck.state()
            label=s['policy']
            if label=='flamingo_fault':raise ValueError('單腳策略回報異常')
            if label.startswith(('flamingo_lift_','flamingo_hold_')) and raised is None:
                side=label.rsplit('_',1)[1];raised=s['t'];emit('抬腳',side=side,board_t=raised)
            if label.startswith('flamingo_lower_') and lower is None:
                lower=s['t'];emit('落腳',policy=label,board_t=lower)
            if lower is not None and label=='stand':break
            if reason is None and lower is None and label.startswith('flamingo_'):
                reason,gap=await stop_condition(duck,step,finish)
                if not reason and raised is not None and step['until']!='native_cycle' and s['t']-raised>=step['seconds']:
                    reason='duration'
                if reason:
                    await duck.rpc('robot.stop')
                    emit('要求提前落腳',reason=reason,front_cm=gap)
            await asyncio.sleep(.05)
        if lower is None:raise ValueError('未觀察到落腳階段')
        end=await duck.wait_for(lambda s:standing(duck,s),stable=.6)
        started=False
        if raised is None and not reason:raise ValueError('未觀察到抬腳')
        raised_s=round(lower-raised,3) if raised is not None else None
        if not reason:
            if step['until']=='native_cycle':reason='native_cycle'
            elif raised_s is not None and raised_s>=step['seconds']:reason='duration'
            else:raise ValueError(f'原生策略已提前落腳，抬腳階段僅 {raised_s} 秒')
        emit('雙腳回站',board_t=end['t'],stable_s=.6)
        return dict(disposition=reason,side=side,raised_phase_s=raised_s,front_cm=gap,
                    standing_board_t=end['t'],standing_verified=True)
    finally:
        if started and duck.ws and not duck.ws.closed:
            await duck.rpc('robot.stop')
            await duck.wait_for(lambda s:standing(duck,s),timeout=8,stable=.6)


async def delegated(duck,step,finish,emit):
    await duck.wait_for(lambda s:standing(duck,s))
    await duck.check(control=True)
    kind='cruise' if step['skill']=='navigation.cruise' else 'laser'
    seconds=step['seconds']
    started=asyncio.create_task(duck.rpc('nooa.mode_start',dict(mode=kind,seconds=seconds),timeout=25))
    key=reason=gap=None
    observed_dot=False
    lost_since=None
    try:
        try:reply=await asyncio.shield(started)
        finally:
            reply=await started
            key=reply.get('session')
        if not key:raise ValueError('未取得模式場次')
        emit('模式接管',mode=kind,session=key)
        begin=time.monotonic()
        while not reason:
            duck.state()
            observation=await duck.rpc('nooa.mode_poll',{'session':key},timeout=4)
            if observation.get('session')!=key:raise ValueError('模式場次已變更')
            reason,gap=await stop_condition(duck,step,finish)
            if step['until']=='dot_lost':
                seen=observation.get('seen')
                if type(seen) is not bool:raise ValueError('追蹤服務沒有回報紅點可見性')
                if seen:
                    observed_dot=True;lost_since=None
                elif observed_dot:
                    if lost_since is None:lost_since=time.monotonic()
                    if time.monotonic()-lost_since>=.4 and not reason:reason='dot_lost'
            if not reason and time.monotonic()-begin>=seconds:reason='duration'
            if not reason:await asyncio.sleep(.15)
        active_s=round(time.monotonic()-begin,3)
        emit('停止條件成立',reason=reason,active_s=active_s,front_cm=gap)
    finally:
        if key:
            reply=await duck.rpc('nooa.mode_stop',{'session':key},timeout=12)
            if reply.get('session')!=key:raise ValueError('停止回執場次不符')
    # A stop ACK can precede the worker releasing its writer. Never advance
    # without both the native final result and fresh idle standing telemetry.
    deadline=time.monotonic()+12
    while True:
        status=await duck.check()
        if status['ready']:
            if kind=='cruise':
                last=status['cruise_last']
                if last['id']!=key or last['result']!='nooa_stop' or last['cleanup_errors']:
                    raise ValueError('巡航退出結果、場次或控制釋放未確認')
            break
        if time.monotonic()>=deadline:raise ValueError('中台未交回控制權')
        await asyncio.sleep(.15)
    end=await duck.wait_for(lambda s:standing(duck,s),stable=.6)
    emit('控制交回',session=key,standing_board_t=end['t'])
    return dict(disposition=reason,session=key,active_s=active_s,front_cm=gap,
                observed_dot=observed_dot if kind=='laser' else None,standing_verified=True)
