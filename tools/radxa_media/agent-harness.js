(() => {
  'use strict';
  const upgrade = document.getElementById('isaac-upgrade');
  if (upgrade && ['127.0.0.1','localhost'].includes(location.hostname) && ['19550','19551'].includes(location.port)) upgrade.hidden = false;
  const $ = id => document.getElementById('h-' + id);
  const terminal = new Set(['succeeded', 'not_found', 'blocked', 'failed', 'cancelled','answered']);
  const labels = {accepted:'已接收',running:'執行中',succeeded:'模擬驗證完成',not_found:'未見目標',blocked:'能力／證據不足',failed:'執行未完成',cancelled:'已取消',answered:'已回答'};
  const toolNames = {observe:'觀察',measure_target:'量測椅子距離',approach:'分段接近',finish:'驗證完成',not_found:'未見椅子',clarify:'需要澄清',accepted:'接收任務',terminal:'任務結束'};
  let submitting = false, active = false, lastEvents = '', listening = false, initialized = false;
  function controls() {
    $('start').disabled = submitting || active || listening;
    $('cancel').disabled = submitting || !active;
    $('input').disabled = submitting || listening;
    for (const name of ['mode','scenario']) $(name).disabled = submitting || active || listening;
    if ($('mic').dataset.supported) $('mic').disabled = submitting || active;
  }
  function modeNote() {
    const replay = $('mode').value === 'replay';
    const simulated = $('mode').value !== 'live_observe';
    $('scenarios').hidden = !simulated;
    $('mode-note').textContent = replay
      ? '合成椅子與深度資料；真正經過 NOOA Predict，但模型回覆為固定測試資料。只支援預填的 10 cm 任務，不驗證自然語言理解與硬體。'
      : simulated ? '每一步真的呼叫所列模型，由模型理解任務並選擇工具。相機／深度／行走使用合成場景，不連接機器人硬體。'
      : '取得目前鏡頭姿態的新照片，送至設定的視覺模型。尚未驗證鏡頭朝前；不啟動實機移動。';
  }
  function render(value) {
    const t = value.task;
    if (!initialized) {
      initialized = true;
      $('mode').value = t?.mode || (value.model_configured ? 'model_simulation' : 'replay');
      if (t?.scenario) $('scenario').value = t.scenario;
      modeNote();
    }
    $('model-info').textContent = value.model?.configured
      ? `真實模型：${value.model.model} · ${value.model.provider === 'inference_hub' ? 'Inference Hub' : 'NOOA registry'}`
      : '真實模型尚未設定；固定回覆測試不呼叫 LLM／VLM。';
    active = !!t && !terminal.has(t.status);
    controls();
    if (!t) return;
    $('status').textContent = labels[t.status] || t.status;
    $('message').textContent = t.message;
    $('task').textContent = t.id.slice(0, 12) + ' · ' + t.input;
    $('environment').textContent = t.mode === 'live_observe' ? '實機相機 · 無實機移動' : t.mode === 'replay' ? '固定模型回覆＋模擬工具' : '真實模型推論＋模擬工具';
    $('planner').textContent = t.planner;
    $('observation').textContent = t.observation?.summary || '尚未觀察';
    $('range').textContent = t.range ? `${t.range.distance_mm} mm（${t.range.source === 'simulation' ? '模擬' : '實測'}）` : '尚無有效目標距離';
    const key = t.id + ':' + t.events.length;
    if (key !== lastEvents) {
      lastEvents = key;
      $('events').replaceChildren(...t.events.map(e => {
        const li = document.createElement('li'), title = document.createElement('strong'), body = document.createElement('p');
        const name = e.action || e.tool || e.kind;
        title.textContent = `${e.sequence}. ${e.kind === 'decision' ? '決策：' : ''}${toolNames[name] || name}` +
          (e.inference && !e.inference.scripted ? ` · 模型耗時 ${(e.inference.latency_ms/1000).toFixed(1)} 秒` : '');
        const result = e.result;
        body.textContent = e.message || result?.summary || (result?.distance_mm != null
          ? `${result.source === 'simulation' ? '模擬' : '實測'}目標距離：${result.distance_mm} mm`
          : result?.simulated_step_mm != null ? `模擬前進 ${result.simulated_step_mm} mm` : '已取得工具結果');
        li.append(title, body); return li;
      }));
    }
  }
  async function poll() {
    try {
      const r = await fetch('/agent-harness/status', {cache:'no-store'});
      if (!r.ok) throw new Error('狀態讀取失敗');
      render(await r.json());
    } catch (e) {
      $('error').textContent = 'controller 連線中斷；任務狀態未知，恢復連線後再確認。';
      $('start').disabled = $('cancel').disabled = true;
    }
    setTimeout(poll, 1000);
  }
  async function command(operation, payload) {
    submitting = true; controls(); $('error').textContent = '';
    try {
      const r = await fetch('/agent-harness/' + operation, {method:'POST',
        headers:{'Content-Type':'application/json','X-Duck-Camera':'1'}, body:JSON.stringify(payload)});
      const data = await r.json();
      if (!r.ok) throw new Error(data.error || '操作未完成');
      render(data);
    } catch (e) { $('error').textContent = e.message; }
    finally {submitting = false; controls();}
  }
  $('start').onclick = () => command('start', {text:$('input').value,mode:$('mode').value,scenario:$('scenario').value});
  $('cancel').onclick = () => command('cancel', {});
  $('mode').onchange = modeNote;
  const Speech = window.SpeechRecognition || window.webkitSpeechRecognition;
  if (Speech) {
    const recognition = new Speech(); recognition.lang = 'zh-TW'; recognition.continuous = false;
    $('mic').dataset.supported = '1';
    $('mic').onclick = () => {
      if (listening) {recognition.abort(); return;}
      try {recognition.start();} catch (e) {$('mic-state').textContent = '語音辨識無法啟動';}
    };
    recognition.onstart = () => {listening=true; $('mic-state').textContent='聆聽中；再次按下停止'; controls();};
    recognition.onresult = e => {$('input').value = e.results[0][0].transcript;};
    recognition.onerror = () => {$('mic-state').textContent='語音辨識未完成，請用文字輸入';};
    recognition.onend = () => {listening=false; controls(); if ($('mic-state').textContent.startsWith('聆聽')) $('mic-state').textContent='請確認辨識文字';};
    window.addEventListener('pagehide', () => recognition.abort());
  } else {$('mic').disabled=true; $('mic-state').textContent='此瀏覽器不支援語音辨識，請用文字輸入';}
  fetch('/native/robots').then(r=>r.json()).then(s=>{$('robot').textContent=s.current.label || 'Duck '+s.current.id;}).catch(()=>{$('robot').textContent='本機開發預覽 · 無硬體';});
  modeNote(); poll();
})();
