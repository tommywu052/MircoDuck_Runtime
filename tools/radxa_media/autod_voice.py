"""Explicit spoken cruise requests, handed to the existing autod service."""
import asyncio
import json
import re


AUTOD_INSTRUCTIONS = (
    '使用者要求開始巡航、開啟自主巡航模式、進入自主導航模式、開始自主漫步或啟動autod，'
    '呼叫duck_autod mode=start；停止巡航、結束自主漫步用mode=stop。'
    '「可以開始巡航嗎」「請幫我啟動自主巡航」是禮貌的操作要求，應呼叫工具。'
    '詢問如何操作、是否支援或功能說明，以及否定、引述、假設，不啟動。'
    '巡航是與雙按B相同的120秒無定位自主展示，不能用move代替或宣稱能到指定目的地。'
    '每次新的明確要求都重新呼叫工具，不沿用上一輪失敗而拒絕。'
    '工具未成功不得說已開始；回覆stopping只說正在停止。'
    '回覆preparing只說正在準備巡航、等待測距或控制就緒，不得說已開始展示。'
    '若逐字稿含混，例如「自主停航」「自行行航」，先確認要開始還是停止，不猜測啟動。'
    '工具因語句不明拒絕時請使用者重說，不要說成巡航功能不支援或不可用。'
)


def cruise_requested(text,mode):
    if mode not in ('start','stop') or not isinstance(text,str):return False
    if re.search(r'不要|不用|不必|別|别|假設|假设|如果|引述|例句|[「『“\"]|\b(?:not|never|quote|if)\b',text,re.I):return False
    if re.search(r'怎麼|怎么|如何|什麼|什么|意思|能否|能不能|會不會|会不会|是否|支援|支持|說明|说明|介紹|介绍|解釋|解释|\b(?:how|what|whether)\b',text,re.I):return False
    target=r'(?:巡航|自主(?:巡航|導航|导航|漫步|展示)|autod|cruise)'
    verb=r'(?:開始|开始|開啟|开启|啟動|启动|進入|进入|start|enable)' if mode=='start' else r'(?:停止|結束|结束|退出|關閉|关闭|暫停|暂停|stop|exit)'
    return bool(re.search(verb+r'\s*(?:一下子|一下)?\s*'+target,text,re.I))


class AutodVoice:
    def __init__(self,agent,path='/run/duck-autod/control.sock'):
        self.agent=agent;self.path=path

    async def dispatch(self,kind,context):
        reader,writer=await asyncio.wait_for(asyncio.open_unix_connection(self.path),.5)
        try:
            writer.write((json.dumps(dict(kind=kind,context=context))+'\n').encode())
            await writer.drain()
            result=json.loads(await asyncio.wait_for(reader.readline(),1.))
            # The downstream id identifies an autod session. The voice RPC id
            # must remain the caller's sequence number so MotionClient can
            # resolve its pending request instead of reporting a false timeout.
            reply={k:result[k] for k in ('ok','mode','state','message','error') if k in result}
            if result.get('id'):reply['autod_session_id']=result['id']
            return reply
        finally:
            writer.close();await writer.wait_closed()

    async def execute(self,mode,context):
        a=self.agent;c=a.core
        if mode not in ('start','stop'):raise ValueError('未知巡航指令')
        if context!=c.context():raise ValueError('控制權已被手動操作更新')
        if a.dry_run:return dict(ok=False,error='驗證模式不啟動巡航')
        if mode=='stop':
            return await self.dispatch('voice_stop',context)
        if a.autod.check():return dict(ok=False,error='已有自主任務執行中')
        if c.plan or c.voice_preparing or c.clock()<c.skill_until:
            return dict(ok=False,error='請先完成目前動作')
        if c.pad and (not c.neutral() or a.pad_body_active):
            return dict(ok=False,error='手柄操作中')
        # Keep native standing/recovery and the gamepad running. Clear only the
        # idle voice overlay before the autod lease checks the same context.
        c.suspend_voice('控制權交給自主巡航');c.cancel('開始自主巡航')
        c.had_overlay=False;a.detached_overlay=False;a.voice_was_driving=False
        a.autod.reset()
        return await self.dispatch('voice_start',context)
