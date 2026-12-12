(() => {
  const $ = id => document.getElementById(id);
  async function post(path, data) {
    const response = await fetch(path, {method:'POST', headers:{'Content-Type':'application/json','X-Duck-Camera':'1'}, body:JSON.stringify(data)});
    const result = await response.json();
    if (!response.ok) throw Error(result.message || result.error || '操作失敗');
    return result;
  }
  for (const test of ['tone', 'mic']) {
    $('native-' + test).onclick = async () => {
      const state = $('native-test-state');
      $('native-tone').disabled = $('native-mic').disabled = true;
      state.textContent = test === 'mic' ? '正在錄製小鴨麥克風，請說話 4 秒…' : '正在播放小鴨喇叭測試音…';
      try {
        const result = await post('/native/test/' + test, {});
        state.textContent = result.message;
        if (test === 'mic') {
          $('native-mic-audio').src = '/native/mic.wav?t=' + Date.now();
          $('native-mic-audio').load();
        }
      } catch (e) { state.textContent = e.message; }
      finally { $('native-tone').disabled = $('native-mic').disabled = false; }
    };
  }
  for (const button of document.querySelectorAll('[data-radxa-action]')) {
    button.onclick = async () => {
      button.disabled = true;
      try {
        const action = button.dataset.radxaAction;
        const result = await post('/native/action', {action, amount: .35, duration_s: 1.2});
        $('native-motion-state').textContent = result.message || result.error || result.reason || result.state;
      } catch (e) { $('native-motion-state').textContent = e.message; }
      finally { button.disabled = false; }
    };
  }
  async function motionStatus() {
    try {
      const s = await fetch('/voice/camera/status').then(r => r.json());
      const m = s.radxa_motion;
      if (m && $('native-motion-state')) {
        const label = m.connected ? ((m.dry_run ? '模擬驗證模式 · ' : '') +
          (m.voice_backup?.ready ? '語音備用待命' : m.voice_backup?.preparing ? '正在準備零速站姿' : m.pad_fresh ? '手柄已連線' : m.voice_backup?.authorized ? '語音資格保留，待喚醒或新指令' : '等待手柄或 Hey Jarvis 喚醒') + ' · ' + (m.gate || '可接受語音動作')) : m.error;
        $('native-motion-state').textContent = (label || '等待語音動作介面') +
          (m.board_temp_c != null ? ' · 主板 '+Number(m.board_temp_c).toFixed(1)+'°C' : '') +
          (m.last_result && m.last_result.message ? ' · '+m.last_result.message : '');
      }
    } catch (_) {}
    setTimeout(motionStatus, 1000);
  }
  motionStatus();
  $('native-sound-pc').onclick = async () => {
    const audio = $('native-sound-audio');
    audio.src = '/sounds/' + encodeURIComponent($('native-sound-tag').value) + '.wav';
    try { await audio.play(); $('native-sound-state').textContent = '正在用這台電腦播放原版聲庫。'; }
    catch (_) { $('native-sound-state').textContent = '請按音訊播放器的播放鍵，並確認電腦輸出裝置。'; }
  };
  $('native-sound-board').onclick = async () => {
    const button = $('native-sound-board'); button.disabled = true;
    $('native-sound-state').textContent = '正在停止收音並測試板上喇叭…';
    try { const result = await post('/native/sound',{sound:$('native-sound-tag').value}); $('native-sound-state').textContent = result.message; }
    catch (e) { $('native-sound-state').textContent = e.message; }
    finally { button.disabled = false; }
  };
  $('native-style-save').onclick = async () => {
    try { await post('/voice/camera/settings',{style:$('native-style').value}); $('native-sound-state').textContent = '對話聲音已套用。'; }
    catch (e) { $('native-sound-state').textContent = e.message; }
  };
  fetch('/voice/camera/status').then(r=>r.json()).then(s=>{ $('native-style').value=s.style; });
  $('native-reply-pc').onclick = async () => {
    try {
      await post('/voice/camera/disable', {});
      const response = await fetch('/native/reply.wav');
      if (!response.ok) throw Error('尚無回覆錄音，請先完成一輪對話。');
      const audio = $('native-sound-audio');
      if (audio.dataset.reply) URL.revokeObjectURL(audio.dataset.reply);
      audio.dataset.reply = URL.createObjectURL(await response.blob());
      audio.src = audio.dataset.reply;
      try { await audio.play(); }
      catch (_) {
        $('native-sound-state').textContent = '已停止收音；請按音訊播放器的播放鍵。';
        return;
      }
      $('native-sound-state').textContent = '已停止收音，正在用電腦重播最近一次送往喇叭的音訊。';
    } catch (e) { $('native-sound-state').textContent = e.message; }
  };
})();
