(() => {
  const select = document.getElementById('voice-model');
  if (!select) return;
  const save = document.getElementById('voice-model-save');
  const retry = document.getElementById('voice-model-retry');
  const state = document.getElementById('voice-model-state');
  let saved = null, latest = null, saving = false, version = 0, timer;
  const label = id => latest?.models.find(m => m.id === id)?.label || id;
  function showState() {
    if (!latest) return;
    const current = latest.pending
      ? `這輪仍用 ${label(latest.active_model)}；結束後改用 ${label(saved)}。`
      : latest.session_online ? `目前使用：${label(saved)}。`
      : `已儲存：${label(saved)}；下次對話使用。`;
    state.textContent = current + (select.value !== saved ? ' 新選擇尚未套用。' : '');
    save.disabled = saving || select.value === saved || !select.value;
  }
  function render(data) {
    const draft = saved !== null && select.value !== saved ? select.value : null;
    latest = data;
    saved = data.selected_model;
    const options = data.models.slice();
    if (!options.some(m => m.id === saved)) options.push({id:saved, label:'目前其他模型：' + saved});
    select.replaceChildren(...options.map(m => new Option(m.label, m.id)));
    select.value = draft && options.some(m => m.id === draft) ? draft : saved;
    select.disabled = false;
    showState();
  }
  async function request(method = 'GET', model) {
    const response = await fetch('/native/voice-model', {method, cache:'no-store',
      ...(method === 'POST' ? {headers:{'Content-Type':'application/json','X-Duck-Camera':'1'}, body:JSON.stringify({model})} : {})});
    const data = await response.json();
    if (!response.ok) throw Error(data.error || '無法確認模型設定，請重新讀取。');
    return data;
  }
  function schedule() {
    clearTimeout(timer);
    timer = setTimeout(refresh, 3000);
  }
  async function refresh() {
    if (saving || document.hidden) { schedule(); return; }
    const ticket = ++version;
    retry.disabled = true;
    try { const data = await request(); if (ticket === version) render(data); }
    catch (e) {
      if (ticket === version) { state.textContent = e.message; save.disabled = true; }
    } finally { if (!saving) retry.disabled = false; schedule(); }
  }
  select.onchange = showState;
  retry.onclick = refresh;
  save.onclick = async () => {
    if (saving) return;
    ++version; saving = true; clearTimeout(timer);
    select.disabled = save.disabled = retry.disabled = true;
    state.textContent = '正在儲存模型…';
    try { const data = await request('POST', select.value); render(data); }
    catch (e) { state.textContent = e.message; }
    finally {
      saving = false; select.disabled = false; retry.disabled = false;
      save.disabled = select.value === saved;
      schedule();
    }
  };
  refresh();
})();
