"""Extract a user-started Flamingo trial from the existing on-board SOMA data stream."""
import asyncio,json,time,os,stat as stat_module
from pathlib import Path
from uuid import uuid4
LOG_ROOT=Path(os.environ.get('DUCK_TELEMETRY_DIR', '/var/lib/microduck-runtime/telemetry'))
TRIALS=Path(os.environ.get('DUCK_TRIALS_DIR', '/var/lib/microduck-runtime/trials'))
BOOT_ID=Path('/proc/sys/kernel/random/boot_id')

def source(status):
    if (status.get('error') or
        status.get('age_s') is None or status['age_s']>.5):
        raise RuntimeError('實機記錄器尚未就緒')
    recording=status.get('recording')
    if recording is not None:
        if not recording.get('ready') or recording.get('error'):
            raise RuntimeError('實機記錄檔尚未開始寫入或已停止更新')
        if recording.get('boot_id')!=BOOT_ID.read_text().strip():
            raise RuntimeError('實機記錄器的開機識別不符，請重新啟動記錄器')
        path=Path(recording['path']).resolve();mode='recorder_reported'
    else:
        if not status.get('runtime_ready'):
            raise RuntimeError('實機記錄器尚未就緒')
        # Compatibility with older SOMA servers whose /api/state has no file
        # identity. Never pin the consumer to a dated experiment directory.
        candidates=list(LOG_ROOT.glob('*.jsonl'))+list(LOG_ROOT.glob('*/*.jsonl'))
        candidates=[p for p in candidates if -.5<=time.time()-p.stat().st_mtime<=2.]
        if not candidates:raise RuntimeError('找不到持續更新的實機記錄檔')
        path=max(candidates,key=lambda p:p.stat().st_mtime_ns).resolve();mode='fresh_file_fallback'
    if not path.is_relative_to(LOG_ROOT.resolve()) or path.suffix!='.jsonl':
        raise RuntimeError('實機記錄器回報的檔案位置無效')
    with path.open('rb') as src:info=os.fstat(src.fileno())
    if not stat_module.S_ISREG(info.st_mode):raise RuntimeError('實機記錄來源不是一般檔案')
    if recording and (info.st_ino!=recording.get('inode') or info.st_dev!=recording.get('device')):
        raise RuntimeError('實機記錄器正在切換檔案，請稍候重試')
    if info.st_size==0 or not -.5<=time.time()-info.st_mtime<=2.:
        raise RuntimeError('實機記錄檔未更新')
    return path,info,mode

def readiness(status):
    try:source(status)
    except (OSError,ValueError,RuntimeError,KeyError,TypeError) as exc:
        return str(exc) if isinstance(exc,RuntimeError) else '無法讀取實機記錄來源，請檢查記錄器'
    return ''

def begin(state,status,model,controller,skill):
    path,stat,mode=source(status)
    stamp=time.time_ns()
    dest=TRIALS/(str(stamp)+'-'+uuid4().hex[:6])
    dest.mkdir()
    meta=dict(request_unix=stamp/1e9,source=str(path),inode=stat.st_ino,device=stat.st_dev,source_selection=mode,byte_offset=stat.st_size,
              boot_id=BOOT_ID.read_text().strip(),model_sha256=model,
              controller_sha256=controller,skill=skill,baseline_policy=state['policy'],baseline_dropped=status['dropped_logs'])
    (dest/'request.json').write_text(json.dumps(meta))
    return dest,meta

def event(trial,name,reply=None):
    with (trial[0]/'requests.jsonl').open('a') as f:
        f.write(json.dumps(dict(unix=time.time(),event=name,reply=reply),ensure_ascii=False)+'\n')

async def extract(trial,rpc):
    dest,meta=trial
    start=meta['request_unix'];seen=False;left_at=None;count=0;phases=[];key=None;last_ns=None;max_gap=0
    last_timing=None;handoff=None
    next_health=0;peak=0.;fault=False;side=None;status='no_motion_seen';last_stamp=start
    import math
    try:
        with Path(meta['source']).open('rb') as src,(dest/'state.jsonl').open('wb') as out,(dest/'health.jsonl').open('w') as health:
            info=os.fstat(src.fileno())
            if info.st_ino!=meta['inode'] or info.st_dev!=meta['device'] or BOOT_ID.read_text().strip()!=meta['boot_id']:
                raise RuntimeError('實機記錄來源已被替換')
            back=max(0,meta['byte_offset']-1024*1024);src.seek(back)
            if back:src.readline()
            while True:
                while True:
                    pos=src.tell();line=src.readline()
                    if not line.endswith(b'\n'):
                        src.seek(pos);break
                    row=json.loads(line);last_stamp=row['received_unix']
                    if last_stamp<start-4.:continue
                    st=row['state'];name=st['policy'];active=name.startswith('flamingo_')
                    if seen and left_at is not None and active and last_stamp>left_at:
                        status='next_trial_started';break
                    out.write(line);count+=1
                    sn=st.get('sensor_read_ns')
                    if sn is not None:
                        if last_ns is not None:max_gap=max(max_gap,sn-last_ns)
                        last_ns=sn
                    if name!=key:phases.append([last_stamp-start,name]);key=name
                    if last_stamp>=start and active:
                        seen=True;left_at=None;fault|=('fault' in name)
                        timing=st.get('flamingo_timing')
                        if isinstance(timing,list) and len(timing)==4:last_timing=timing
                        if name.endswith(('_left','_right')):side=name.rsplit('_',1)[1]
                        g=st.get('safety',{}).get('gravity')
                        if g:peak=max(peak,math.degrees(math.acos(max(-1.,min(1.,-g[2])))))
                    if seen and not active and left_at is None:
                        left_at=last_stamp;handoff=name
                    if left_at is not None and last_stamp-left_at>=5.:status='complete';break
                out.flush()
                if status in ('complete','next_trial_started'):break
                if time.monotonic()>=next_health:
                    try:
                        h=await rpc('robot.health')
                        health.write(json.dumps(dict(unix=time.time(),health=h))+'\n');health.flush()
                    except (OSError,RuntimeError,asyncio.TimeoutError):pass
                    next_health=time.monotonic()+1.
                if not seen and time.time()-start>=12:break
                if time.time()-last_stamp>6.:status='source_stalled';break
                await asyncio.sleep(.1)
            if seen and status=='no_motion_seen':status='window_ended'
    except Exception as e:status='reader_error';event(trial,'reader_error',str(e))
    finally:
        report=dict(controller_timing=last_timing,controller_hold_confirmed=(last_timing[3]>=0 if last_timing else None),
                    controller_abort_code=(last_timing[2] if last_timing else None),returned_policy=handoff,status=status,motion_seen=seen,side=side,fault_seen=fault,frames=count,peak_tilt_deg=peak,
                    max_sensor_gap_ms=max_gap/1e6,phases=phases,post_window_s=(last_stamp-left_at if left_at else 0))
        tmp=dest/'summary.tmp';tmp.write_text(json.dumps(report,indent=2));tmp.replace(dest/'summary.json')
