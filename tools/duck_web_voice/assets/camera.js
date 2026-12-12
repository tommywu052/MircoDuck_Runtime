(() => {
  const root = document.getElementById('camera-voice-panel');
  if (!root) return;
  const $ = id => document.getElementById(id);
  const labels = {disabled:'已停止收音', standby:'待機 · 等待 Hey Jarvis', awake:'對話中', calibrate:'校正底噪'};
  const phases = {idle:'', transition:'切換中', listening:'正在聽，請說話', wake_listening:'本機偵測喚醒詞', thinking:'正在理解語音與畫面', speaking:'小鴨正在回答', style_cue:'聲音模式提示', calibrating:'請保持安靜 4 秒', error:'暫時無法使用'};
  let initialized = false, dirty = false, busy = false, previewBusy = false, objectURL = null, lastEvents = '';
  async function refresh() {
    try {
      const response = await fetch('/voice/camera/status', {cache:'no-store'});
      if (!response.ok) throw new Error();
      const s = await response.json();
      root.querySelectorAll('button').forEach(b => b.disabled = busy || !s.configured);
      if (!s.configured) { $('camera-state').textContent = s.error; return; }
      $('camera-state').textContent = s.pending ? '正在切換至 '+(labels[s.requested] || s.requested)+'；等待目前錄放音結束…' :
        (labels[s.mode] || s.mode)+' · '+(phases[s.phase] || s.phase)+(s.idle_remaining !== null ? ' · 約 '+s.idle_remaining+' 秒後待機' : '');
      if (s.error) $('camera-state').textContent += ' · '+s.error;
      $('camera-state').textContent += ' · '+({duck:'原版鴨叫＋中文字幕',cartoon:'卡通變聲中文',human:'原本人聲中文'}[s.style] || '');
      const photo=s.image_delivery||{state:'idle'};
      const photoLabels={idle:'尚未送出照片',disabled:'這一輪未開啟自動附圖',capturing:'正在拍攝新照片',captured:'已拍攝，準備送出',sent:'照片已送出，等待 Azure 確認',accepted:'Azure 已確認接收照片',failed:photo.error||'照片傳送失敗',cancelled:'本次拍照已取消'};
      $('camera-image-state').textContent=(photoLabels[photo.state]||photo.state)+(photo.at?' · '+new Date(photo.at*1000).toLocaleTimeString('zh-TW'):'');
      if($('voice-image-state'))$('voice-image-state').textContent=$('camera-image-state').textContent+(s.vision?' · 語音對話會自動附上當下照片':' · 自動附圖已關閉，可按拍照描述');
      if (!initialized || !dirty) { $('camera-idle').value = s.idle_seconds; $('camera-vision').checked = s.vision; $('camera-sensitivity').value = s.sensitivity || 'sensitive'; $('camera-captions').checked = s.captions !== false; $('camera-mic-gain').value=s.mic_gain||8; $('camera-volume').value=s.volume||3; if ($('camera-wake-word')) $('camera-wake-word').checked = s.wake_word_enabled === true; initialized = true; }
      const m = s.metrics || {};
      $('camera-metrics').textContent = (s.calibrated ? '已校正底噪' : '尚未校正底噪')+
        ' · 喚醒分數 '+Number(m.wake_score || 0).toFixed(3)+' · '+(m.speech ? '偵測到人聲' : '未偵測到人聲')+
        ' · 麥克風增益 '+Number(m.input_gain || 1).toFixed(0)+' 倍'+
        ' · 原始語音頻帶 RMS '+Number(m.band_rms||0).toFixed(1)+' · 送出 RMS '+Number(m.processed_rms||0).toFixed(0)+
        ' · 高於校正底噪 '+Number(m.level_above_noise_db||0).toFixed(1)+' dB'+
        (s.last_image_ok ? ' · 最近對話已送出當下畫面' : ' · 尚無本輪畫面');
      const t = s.latency || {}, seconds = v => v == null ? '—' : Number(v).toFixed(1)+' 秒';
      $('camera-transport').textContent = s.transport === 'websocket' ? 'WebSocket 即時音訊 · 每 80 毫秒傳送，不等待整句錄完。停頓約 0.65 秒後由 Realtime 判斷句尾。' : '相容模式：每段收音 4 秒，長句最多 12 秒；需更新相機韌體才能即時串流。';
      $('camera-latency').textContent = s.transport === 'websocket' ? '最近一輪：雲端判定句尾到首段音訊 '+seconds(t.cloud_first_audio_seconds)+' · 判定句尾到送往喇叭 '+seconds(t.speech_end_to_play_seconds) : '最近一輪：收音與處理 '+seconds(t.capture_seconds)+' · 送出到首段回音 '+seconds(t.cloud_first_audio_seconds)+' · 開始收音到送播 '+seconds(t.capture_start_to_play_seconds);
      const encoded = JSON.stringify(s.events);
      if (encoded !== lastEvents) {
        lastEvents = encoded;
        $('camera-log').replaceChildren(...s.events.map(e => {
          const p = document.createElement('p'); p.textContent = ({user:'參考轉寫', assistant:'小鴨', system:'狀態', action:'動作'}[e.role] || e.role)+'：'+e.text; return p;
        }));
      }
    } catch (_) { $('camera-state').textContent = '連不到對話服務，請確認 UNO Q 已開機。'; }
  }
  async function command(action, data={}) {
    busy = true; root.querySelectorAll('button').forEach(b => b.disabled = true);
    try {
      const r = await fetch('/voice/camera/'+action, {method:'POST', headers:{'Content-Type':'application/json','X-Duck-Camera':'1'},body:JSON.stringify(data)});
      if (!r.ok) throw new Error((await r.json()).error || '操作未完成');
      if (action === 'settings') dirty = false;
      busy = false; await refresh();
    } catch (e) { $('camera-state').textContent = e.message; }
    finally { busy = false; }
  }
  root.querySelectorAll('[data-camera-action]').forEach(b => b.addEventListener('click',()=>command(b.dataset.cameraAction)));
  $('camera-settings').addEventListener('input',()=>{dirty=true;});
  $('camera-settings').addEventListener('change',()=>{dirty=true;});
  $('camera-settings').addEventListener('submit', e => {e.preventDefault();command('settings',{...($('camera-wake-word') ? {wake_word_enabled:$('camera-wake-word').checked} : {}),idle_seconds:Number($('camera-idle').value),vision:$('camera-vision').checked,sensitivity:$('camera-sensitivity').value,captions:$('camera-captions').checked,mic_gain:Number($('camera-mic-gain').value),volume:Number($('camera-volume').value)});});
  async function preview() {
    if (previewBusy || !$('camera-preview').checked || document.hidden) return;
    previewBusy = true;
    try {
      const r = await fetch('/voice/camera/frame',{cache:'no-store'});
      if (!r.ok) return;
      const next = URL.createObjectURL(await r.blob());
      if (objectURL) URL.revokeObjectURL(objectURL);
      objectURL = next; $('camera-frame').src = next; $('camera-frame').hidden = !$('camera-preview').checked;
    } finally { previewBusy = false; }
  }
  $('camera-preview').addEventListener('change',()=>{ $('camera-frame').hidden = !$('camera-preview').checked; preview().catch(()=>{}); });
  async function tick() { await refresh(); await preview().catch(()=>{}); setTimeout(tick,1500); }
  tick();
})();
