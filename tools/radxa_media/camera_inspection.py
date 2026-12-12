"""Bounded head observation, one labelled image result, no body movement."""
import asyncio
from contextlib import asynccontextmanager
from phone_audio import voice_turn_active


def camera_turn_active(runtime):
    # A phone lease keeps the board microphone disabled while allowing tools.
    return (runtime.vision and not runtime.closed and voice_turn_active(runtime)
            and (runtime.mode == 'awake' or runtime.desired == 'disabled'))

VIEWS = ('current', 'front', 'left', 'right', 'up', 'down', 'around')
LABELS = {'current': '目前視野', 'front': '前方', 'left': '左側', 'right': '右側',
          'up': '上方', 'down': '下方'}


def camera_view(args):
    if not isinstance(args, dict) or set(args)-{'view'} or args.get('view', 'current') not in VIEWS:
        raise ValueError('相機方向參數無效')
    return args.get('view', 'current')


def combine_views(photos):
    if len(photos) == 1:
        return photos[0][1]
    import cv2
    import numpy as np
    tiles = []
    for view, jpeg in photos:
        pixels = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if pixels is None:
            raise RuntimeError('觀察照片解碼失敗')
        height, width = pixels.shape[:2]
        scale = min(360/width, 640/height)
        resized = cv2.resize(pixels, (round(width*scale), round(height*scale)))
        tile = np.zeros((680, 360, 3), np.uint8)
        tile[40:40+resized.shape[0], :resized.shape[1]] = resized
        cv2.putText(tile, view.upper(), (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
        tiles.append(tile)
    ok, jpeg = cv2.imencode('.jpg', np.hstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise RuntimeError('觀察照片編碼失敗')
    return jpeg.tobytes()


@asynccontextmanager
async def no_lease():
    yield


async def inspect_scene(runtime, view, current):
    def valid():
        return current() and camera_turn_active(runtime)
    async def capture():
        if not valid():
            raise RuntimeError('取像已停用或本輪已取消')
        jpeg = await runtime.requested_image()
        if not jpeg or not valid():
            raise RuntimeError('未取得本輪照片')
        return jpeg
    if not valid():
        raise RuntimeError('取像已停用或本輪已取消')
    if view == 'current':
        return await capture(), '僅目前鏡頭視野，未轉頭；不能推斷畫面之外。'
    photos, failure = [], ''
    hub = getattr(runtime.device, 'camera_hub', None)
    # One explicit observation may contain several views. Keep capture alive
    # between those photos, without encoding unused frames or overriding warmup.
    async with hub.capture_lease() if hub else no_lease():
        for side in ('left', 'front', 'right') if view == 'around' else (view,):
            try:
                if not runtime.motion:
                    raise RuntimeError('頭部控制未連線')
                jpeg = await runtime.motion.camera_snapshot(
                    'center' if side == 'front' else side,
                    runtime.motion.action_context(), capture, valid)
                photos.append((side, jpeg))
            except (RuntimeError, OSError, TimeoutError) as error:
                if not valid():
                    raise RuntimeError('觀察已取消') from error
                failure = str(error)
                break
        if not photos:
            photos.append(('current', await capture()))
    note = '本輪實際拍攝：'+ '、'.join(LABELS[side] for side, _ in photos)+'。'
    if len(photos) > 1:
        note += '圖片各欄依序標示 '+', '.join(side.upper() for side, _ in photos)+'，是不同方向的新照片。'
    if failure:
        note += '指定方向未完整確認：'+failure+'。先簡短說明未能完整轉向，只描述實際照片，不把目前視野稱作指定方向。'
    if view == 'around':
        note += '僅頭部可見的左右與前方，沒有機身旋轉、沒有背後照片；不可宣稱已檢查360度。'
    note += '僅描述照片可見內容，不推斷畫面外。'
    return await asyncio.to_thread(combine_views, photos), note
