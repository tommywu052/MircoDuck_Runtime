(() => {
  const grid = document.getElementById('tof-grid');
  if (!grid) return;
  const state = document.getElementById('tof-state');
  const summary = document.getElementById('tof-summary');
  const start = document.getElementById('tof-start');
  const stop = document.getElementById('tof-stop');
  const raw = document.getElementById('tof-raw');
  const counts = document.getElementById('tof-counts');
  const labels = {0:'未更新',1:'訊號弱',2:'相位異常',3:'變異過大',4:'不一致',5:'可靠',
    6:'首筆待確認',7:'訊號不一致',8:'訊號弱',9:'脈衝合併',10:'新目標待確認',
    11:'量測不一致',12:'邊緣模糊',13:'目標不一致',255:'無目標'};
  let latest = null, savedMask={enabled:false,cells:[]}, draft=new Set(), dirty=false;
  const maskEnabled=document.getElementById('tof-mask-enabled');
  const maskEdit=document.getElementById('tof-mask-edit');
  const maskState=document.getElementById('tof-mask-state');
  function selection() {
    cells.forEach((cell,i)=>cell.classList.toggle('mask-selected',draft.has(i)));
    maskState.textContent=`選取 ${draft.size} 格`+(dirty?'（尚未儲存）':'（已儲存；'+(savedMask.enabled?'啟用':'停用')+'）');
  }
  function loadMask(value) {
    savedMask=value;
    if (!dirty) { draft=new Set(value.cells); maskEnabled.checked=value.enabled; }
    selection();
  }
  const cells = Array.from({length:64}, (_, i) => {
    const cell = document.createElement('div');
    cell.className = 'tof-cell'; cell.setAttribute('role', 'gridcell');
    cell.textContent = '—'; cell.title = `第 ${Math.floor(i/8)+1} 列、第 ${i%8+1} 欄`;
    cell.onclick=()=>{ if (!maskEdit.checked) return;
      if(draft.has(i)) draft.delete(i); else draft.add(i);
      dirty=true; selection();
    };
    cell.tabIndex=0;
    cell.onkeydown=e=>{if(e.key==='Enter'||e.key===' '){e.preventDefault();cell.click();}};
    grid.appendChild(cell); return cell;
  });
  let enabled = false, timer = null;
  function clear() {
    cells.forEach((cell,i)=>{ cell.textContent='—'; cell.style.background=''; cell.className='tof-cell';
      cell.title=`第 ${Math.floor(i/8)+1} 列、第 ${i%8+1} 欄；目前沒有即時資料`; });
    summary.textContent = '';
    counts.textContent = '';
    selection();
  }
  function render(s) {
    if (s?.mask) loadMask(s.mask);
    if (!s || !s.fresh || !s.frame) { clear(); return; }
    const excluded=new Set(savedMask.enabled?savedMask.cells:[]);
    const f=s.frame, valid=[], histogram={}; let tentative=0;
    f.distance_mm.forEach((mm,i)=>{
      const n=f.nb_target_detected?.[i], hasTarget=n===undefined || n>0;
      const masked=excluded.has(i);
      const code=f.status[i], good=!masked && hasTarget && code===5 && mm>0;
      const uncertain=!masked && hasTarget && (code===6 || code===9) && mm>=0;
      const label=n===0?'無目標':labels[code] || '未知狀態';
      const cell=cells[i]; histogram[code]=(histogram[code]||0)+1;
      cell.title=`第 ${Math.floor(i/8)+1} 列、第 ${i%8+1} 欄；目標數 ${n??'未提供'}；原始距離 ${mm} mm；S${code} ${label}`+
        (good?'':'；此距離不可當成可靠障礙物量測');
      cell.className='tof-cell'+(masked?' masked':'')+(good?' valid':uncertain?' tentative':'')+(raw.checked?' raw':'');
      cell.replaceChildren();
      if (raw.checked) {
        const number=document.createElement('span'), status=document.createElement('small');
        number.textContent=Math.round(mm); status.textContent=`${masked?'遮罩 · ':''}N${n??'?'} S${code} ${label}`;
        cell.append(number,status);
      } else cell.textContent=masked?'遮罩':good?Math.round(mm):uncertain?Math.round(mm)+'?':n===0?'無目標':label;
      cell.style.background=good||uncertain?`hsl(${Math.min(1,Math.max(0,mm/2000))*220} 68% 30%)`:'';
      if (good) valid.push(mm);
      if (uncertain) tentative++;
    });
    summary.textContent=`${s.sensor||'ToF'} · ${s.hz||'—'} Hz（感測器設定） · 序號 ${f.seq} · ${f.nb_target_detected?'含每格目標數':'舊版未提供目標數'} · 可靠 ${valid.length}/64 · 待確認 ${tentative}/64 · 遮罩 ${excluded.size} 格（盲區）`+
      (valid.length?` · 最近 ${Math.round(Math.min(...valid))} mm`:'')+` · ${s.age_s} 秒前`;
    selection();
    counts.textContent=Object.entries(histogram).map(([code,n])=>`S${code} ${labels[code]||'未知'}：${n}`).join(' · ');
  }
  raw.onchange=()=>render(latest);
  maskEnabled.onchange=()=>{dirty=true;selection();};
  document.getElementById('tof-mask-right7').onclick=()=>{draft=new Set([7,15,23,31,39,47,55]);dirty=true;selection();};
  document.getElementById('tof-mask-clear').onclick=()=>{draft.clear();dirty=true;selection();};
  document.getElementById('tof-mask-save').onclick=async()=>{
    try {
      const r=await fetch('/native/tof/mask',{method:'POST',headers:{'X-Duck-Camera':'1','Content-Type':'application/json'},
        body:JSON.stringify({enabled:maskEnabled.checked,cells:[...draft]})});
      if(!r.ok) throw Error('遮罩儲存失敗');
      dirty=false;loadMask(await r.json());
      if(latest) latest.mask=savedMask;
      render(latest);
    }catch(e){maskState.textContent=e.message;}
  };
  fetch('/native/tof/mask').then(r=>{if(!r.ok)throw Error('遮罩設定讀取失敗');return r.json();})
    .then(loadMask).catch(e=>{maskState.textContent=e.message;});
  async function control(action) {
    const r = await fetch('/native/tof/'+action, {method:'POST',
      headers:{'X-Duck-Camera':'1'}});
    if (!r.ok) throw Error('深度顯示連線失敗');
    return r.json();
  }
  async function tick() {
    if (!enabled || document.hidden) return;
    try {
      // POST renews a short viewer lease; GET status alone never starts a stream.
      const s = await control('poll');
      state.textContent = s.message;
      latest = s;
      start.disabled = s.running; stop.disabled = !s.running;
      render(s);
      if (!s.running) enabled = false;
    } catch (e) {
      state.textContent = e.message; latest=null; clear(); enabled = false;
      start.disabled = false; stop.disabled = true;
    }
    if (enabled) timer = setTimeout(tick, 250);
  }
  start.onclick = async () => {
    start.disabled = true;
    try { await control('start'); enabled = true; clearTimeout(timer); tick(); }
    catch (e) { state.textContent = e.message; start.disabled = false; }
  };
  async function halt() {
    enabled = false; latest=null; clearTimeout(timer); clear();
    start.disabled = false; stop.disabled = true;
    state.textContent = '深度顯示已停止';
    try { await control('stop'); } catch (_) {}
  }
  stop.onclick = halt;
  document.addEventListener('visibilitychange', () => { if (document.hidden) halt(); });
  window.addEventListener('pagehide', () => {
    enabled = false;
    fetch('/native/tof/stop', {method:'POST',keepalive:true,headers:{'X-Duck-Camera':'1'}}).catch(()=>{});
  });
})();
