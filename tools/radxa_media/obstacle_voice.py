"""Read-only voice view of the same calibrated cruise distance as the phone UI."""
import asyncio
import math
import os
import time

import aiohttp
from remote import DEFAULT_HOST


DISTANCE_INSTRUCTIONS = (
    '詢問前方障礙物多遠、距離多少、離牆多近、前面是否有近障礙時，'
    '必須在本輪重新呼叫 duck_action action=status 讀取 obstacle；這是唯讀查詢，不是動作要求。'
    '即使上一輪剛查過也必須重新查詢，不得沿用對話裡的數字。'
    '純距離問題不拍照、不轉頭、不行走，也不呼叫 duck_obstacle 切換模式。'
    'obstacle 與手機狀態列使用相同的自主巡航 ToF 資料，已套用巡航的機身遮罩與地面過濾。'
    'available=true 才能根據 distance_cm 回答「目前前方障礙淨距約 X 公分」。'
    '這是模型前緣的行進淨距，不是感測器到物件的直線距離；不把回波辨認成牆、人或特定物件。'
    'available=false 時只簡短說明 message，不沿用舊距離、不從照片或原始 ToF 猜距離。'
    '沒有有效回波不代表前方暢通，量測不能代表左右、後方或整條路線都安全。'
    '若問特定物件距離，只能提供前方淨距並說明不能確認就是該物件；'
    '若同時需要辨識物品，才另用 duck_camera，不能把單張照片當成測距。'
)


async def read_cruise_status():
    host = '127.0.0.1' if os.environ.get('RADXA_LOCAL') == '1' else os.environ.get('RADXA_HOST', DEFAULT_HOST)
    value = None
    try:
        # Reading cruise status renews its ToF demand. With no open UI the
        # sensor may be asleep; allow its existing owner to acquire a frame.
        async with asyncio.timeout(2.2):
            async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=1.8)) as session:
                for attempt in range(10):
                    started = time.monotonic()
                    async with session.get(f'http://{host}:8096/api/state') as response:
                        response.raise_for_status()
                        state = await response.json()
                    if not isinstance(state, dict):
                        return None
                    value = state.get('obstacle_safety')
                    if not isinstance(value, dict):
                        return None
                    # The first frames after wake can have no confirmed
                    # obstacle while cruise's temporal filter fills up.
                    if value.get('fresh') is True and value.get('front_gap_m') is not None:
                        # A slow HTTP reply must not present its old sample as current.
                        return {**value, 'fresh': time.monotonic()-started <= .9}
                    if attempt < 9:
                        await asyncio.sleep(.15)
        return value
    except (aiohttp.ClientError, asyncio.TimeoutError, ValueError):
        return None


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def distance_summary(obstacle):
    o = obstacle if isinstance(obstacle, dict) else {}
    result = dict(available=False, source='autod.obstacle_safety.front_gap_m',
                  distance_cm=None, scope='自主巡航模型前緣的前方淨距；與手機狀態列相同',
                  ground_filtered=False, state='unavailable')
    if o.get('enabled') is not True:
        return {**result, 'message': '目前沒有可用的自主巡航測距資料。'}
    if o.get('fresh') is not True:
        return {**result, 'state': 'stale', 'message': '目前自主巡航測距尚無新鮮有效資料，無法確認前方距離。'}
    gap = o.get('front_gap_m')
    if not finite(gap) or gap < 0:
        return {**result, 'state': 'no_valid_return', 'message': '自主巡航目前沒有有效前方障礙淨距，不能判定前方完全暢通。'}
    cm = math.floor(gap*100+.5)  # Match the phone's Math.round for nonnegative distances.
    return {**result, 'available': True, 'state': 'measured', 'distance_cm': cm,
            'ground_filtered': True, 'floor_profile': o.get('floor_profile'),
            'message': f'目前前方障礙淨距約 {cm} 公分；與巡航狀態列相同，未辨識物件。'}


def voice_status(response, cruise=None):
    # Never fall back to the native guard's nearest_mm (a different pipeline).
    if response.get('ok') is not True:
        return {'ok': False, 'error': response.get('error', '目前無法取得板端狀態'),
                'obstacle': distance_summary(None)}
    return {**{k: response[k] for k in ('ok', 'policy', 'neutral', 'pad_connected', 'speaking',
                'board_temp_c', 'autod_active', 'autod_voice_supported') if k in response},
            'state': 'observed', 'observed_at': time.time(), 'obstacle': distance_summary(cruise)}
