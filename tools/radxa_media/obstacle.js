(() => {
 const panel=document.getElementById('obstacle-panel');if(!panel)return;
 const mode=document.getElementById('obstacle-mode'),state=document.getElementById('obstacle-state');
 const detail=document.getElementById('obstacle-detail');let selected=false,lastError='';
 const names={off:'關閉',monitor:'監看（不干預）',assist:'輔助（限制前進）'};
 let groundDirty=false,groundSelection=new Set(),bodyMask=new Set();
 const groundToggle=document.getElementById('ground-enabled'),groundControl=document.getElementById('ground-control-state');
 const location=c=>`第 ${c.row} 列第 ${c.col} 欄：${Math.round(c.distance_mm)} mm${c.height_above_ground_mm!=null?'，離地 '+c.height_above_ground_mm+' mm':''}${c.ground_reason?'（'+c.ground_reason+'）':''}`;
 const reportText=r=>r?` · 選定 ${r.selected_cells.length} 格，成功 ${r.accepted_cells.length} 格，未納入 ${r.rejected_cells.length} 格`+(r.rejected_cells.length?'：'+r.rejected_cells.map(i=>`${Math.floor(i/8)+1}/${i%8+1} ${r.reject_reasons[i]}`).join('；'):''):'';
 const twist=v=>v?`前進 ${v.vx.toFixed(3)} m/s · 側移 ${v.vy.toFixed(3)} m/s · 轉向 ${v.vyaw.toFixed(3)} rad/s`:'尚無行走指令';
 function render(s){
   if(!selected&&s.mode)mode.value=s.mode;
   state.textContent=(lastError?lastError+' · ':'')+`${names[s.mode]||'尚未部署 v2'} · ${s.connected?'已連線':'板端連線過期'} · ${s.message||''}`;
   detail.textContent=[`資料：${s.fresh?'即時':'過期／等待'} · 年齡 ${s.age_s??'—'} s · 序號 ${s.seq??'—'}`,
    s.pad_mode_notice?'手柄切換：'+s.pad_mode_notice:'',
    s.limited_height_observation?'地面未確認：上半部連續可靠近障礙仍攔停；下半部僅警示，不保證低矮物避障':'',
    s.uncertainty_policy==='warn_continue'?(s.latched&&s.latch_scope==='upper_half'?'先前已確認上半部障礙：保持停步，直到可靠清空並回中':'感測不確定：警示續行，不取消剩餘步數；此時不保證避障'):'',
    `遮罩：${s.mask_matches?'PC／板端一致':'未同步'} · ${s.mask?.enabled?s.mask.cells.length:0} 格`,
    `最近走廊回波：${s.nearest_mm??'—'} mm · 停步門檻 ${s.stop_mm??'—'} mm · 警戒 ${s.warning_mm??'—'} mm`,
    s.temporal_filter?`時間濾波：至少 ${s.temporal_filter.min_hits} 筆、跨越 ${s.temporal_filter.min_span_s} s、出現比例 ${Math.round(s.temporal_filter.min_occupancy*100)}%；待確認時最高 0.08 m/s，不取消語音步數`:'',
    `中央四欄可靠點數：${s.central_column_counts?Object.values(s.central_column_counts).join(' / '):'—'}（稀疏資料，不代表整區空曠）`,
    `${s.level==='unknown'?'近距離待確認回波':'阻擋證據'}：${s.blocking_cells?.length?s.blocking_cells.map(location).join('；'):'目前沒有阻擋格／等待新版資料'}`,
    `頭部朝前：${s.head_forward===undefined?'—':s.head_forward?'是':'否／姿態過期'} · 地面排除：${s.ground?.enabled?(s.ground.active?'套用中，排除 '+s.ground.excluded_cells.length+' 格':s.ground.message):'關閉'}`,
    s.ground?.kind==='kinematic'?`運動學：實測關節＋IMU · 姿態年齡 ${s.ground.pose_age_s??'—'} s · ToF 離地 ${s.ground.sensor_height_mm?.toFixed(1)??'—'} mm · CAD 名目光學方向，待實機核對`:'',
    s.lower_field_hits?'回波集中下方：可能是地板、桌緣或低矮物，尚不能視為可通行':'',
    `解除條件：${s.release_requirements?.length?s.release_requirements.join('；'):'未停步鎖定'}`,
    s.last_intervention?`最近攔截（${s.last_intervention.source}）：${s.last_intervention.message}；要求 ${twist(s.last_intervention.requested)} → ${twist(s.last_intervention.output)}`:'',
    `原始指令：${twist(s.requested)}`,`評估輸出：${twist(s.candidate)}`,`實際轉送：${twist(s.output)}`,
    `來源：${s.source||'—'} · 指令年齡 ${s.command_age_s??'—'} s · ${s.intervening?'正在干預':s.would_intervene?'監看判斷會攔截':'未攔截'} · ${s.latched?'停步鎖定，通道恢復後請回中':'未鎖定'}`].filter(Boolean).join('\n');
   bodyMask=new Set(s.pc_mask?.enabled?s.pc_mask.cells:[]);
   if(groundToggle&&!groundDirty)groundToggle.checked=!!(s.ground_tracker?.enabled||s.ground_config?.enabled);
   const trackerState=document.getElementById('ground-tracker-state');
   if(trackerState)trackerState.textContent=s.ground?.kind==='kinematic'?s.ground.message:(s.ground_tracker?`${s.ground_tracker.message}${s.ground_tracker.candidate_cells!=null?' · 穩定地面候選 '+s.ground_tracker.candidate_cells+' 格':''}${s.ground_tracker.sensor_plane_distance_mm!=null?' · 感測器至平面 '+s.ground_tracker.sensor_plane_distance_mm+' mm':''}`:'等待平面服務');
   const floor=new Set(s.fresh&&s.ground?.active?s.ground.excluded_cells:[]);
   const blocked=new Set(s.fresh&&s.level==='blocked'?s.blocking_indices||[]:[]);
   document.querySelectorAll('#tof-grid .tof-cell').forEach((cell,i)=>{cell.dataset.obstacle=blocked.has(i)?'true':'false';cell.dataset.ground=floor.has(i)?'true':'false';});
 }
 mode.onchange=()=>{selected=true;lastError='';};
 async function apply(value){
  try{
   const r=await fetch('/native/obstacle',{method:'POST',headers:{'X-Duck-Camera':'1','Content-Type':'application/json'},body:JSON.stringify({mode:value})});
   if(!r.ok)throw Error(await r.text());selected=false;lastError='';render(await r.json());
  }catch(e){lastError=e.message;state.textContent=e.message;}
 }
 document.getElementById('obstacle-apply').onclick=()=>apply(mode.value);
 document.getElementById('obstacle-off').onclick=()=>apply('off');
 async function poll(){if(document.hidden)return;try{const r=await fetch('/native/obstacle');if(!r.ok)throw Error(await r.text());render(await r.json());}catch(e){state.textContent=e.message;}}
 const groundState=document.getElementById('obstacle-ground-state');
 const previewButton=document.getElementById('obstacle-ground-preview');
 if(previewButton) previewButton.onclick=async()=>{
  const grid=document.getElementById('obstacle-ground-grid');grid.replaceChildren();
  groundState.textContent='PC 正在估計；不改寫行走命令…';
  try{
   const r=await fetch('/native/obstacle/ground-preview',{method:'POST',headers:{'X-Duck-Camera':'1'}});
   if(!r.ok)throw Error(await r.text());const g=await r.json();
   groundState.textContent=`序號 ${g.seq??'—'} 單幀預覽 · ${g.message}`+
    (g.available?` · 地面候選 ${g.ground_cells.length} 格 · 擬合誤差 ${g.rmse_mm} mm`:'')+
    (g.remaining_hits?.length?` · 排除候選後仍在門檻內：${g.remaining_hits.map(location).join('；')}`:' · 沒有其餘門檻內點，不代表已確認可通行');
   const data=new Map((g.cells||[]).map(c=>[c.index,c]));
   for(let i=0;i<64;i++){
    const c=data.get(i),cell=document.createElement('div');
    cell.className='ground-preview-cell'+(c?.ground?' ground':'');
    cell.textContent=c?`${c.distance_mm}${c.ground?' 地面?':''}`:'—';
    cell.title=`第 ${Math.floor(i/8)+1} 列、第 ${i%8+1} 欄；單幀估計，非實機校正`;
    grid.appendChild(cell);
   }
  }catch(e){groundState.textContent=e.message;}
 };
 if(groundToggle){
  const edit=document.getElementById('ground-edit');
  function drawSelection(){
   document.querySelectorAll('#tof-grid .tof-cell').forEach((c,i)=>c.dataset.groundSelected=groundSelection.has(i)?'true':'false');
   groundControl.textContent=`指定地面 ${groundSelection.size} 格（草稿）；校正後仍需啟用開關。藍色虛線框為已排除地面，格子保留原始距離。`;
  }
  groundToggle.onchange=()=>{groundDirty=true;};
  edit.onchange=()=>{if(edit.checked){const m=document.getElementById('tof-mask-edit');if(m)m.checked=false;}};
  document.getElementById('tof-grid').addEventListener('click',e=>{
   if(!edit.checked)return;const cell=e.target.closest('.tof-cell');if(!cell)return;
   e.stopPropagation();const i=[...cell.parentNode.children].indexOf(cell);
   if(i<32||bodyMask.has(i)){groundControl.textContent='只能選取下半部、未被機身遮罩排除的格子';return;}
   if(groundSelection.has(i))groundSelection.delete(i);else groundSelection.add(i);drawSelection();
  },true);
  document.getElementById('ground-bottom').onclick=()=>{groundSelection=new Set(Array.from({length:24},(_,i)=>i+40).filter(i=>!bodyMask.has(i)));edit.checked=true;drawSelection();};
  document.getElementById('ground-clear').onclick=()=>{groundSelection.clear();drawSelection();};
  async function groundCommand(operation){
   groundControl.textContent=operation==='calibrate_zones'?'PC 正在收集地面樣本，請保持頭部與機身不動…':'正在更新地面設定…';
   try{
    const r=await fetch('/native/obstacle/ground',{method:'POST',headers:{'X-Duck-Camera':'1','Content-Type':'application/json'},body:JSON.stringify({operation,cells:[...groundSelection]})});
    if(!r.ok)throw Error(await r.text());const v=await r.json();groundDirty=false;groundToggle.checked=!!v.enabled;
    groundControl.textContent=(v.message||(v.enabled?'地面排除已啟用；角度改變會停止套用':'地面排除已關閉'))+reportText(v.calibration)+(v.model?.kind==='zones'?' · 地面基準：'+Object.entries(v.model.zones).map(([i,d])=>`${Math.floor(i/8)+1}/${i%8+1}=${(Array.isArray(d)?d:[d]).map(Math.round).join(' / ')} mm`).join('；'):'');
   }catch(e){groundControl.textContent=e.message;}
  }
  document.getElementById('ground-apply').onclick=()=>groundCommand(groundToggle.checked?'kinematic':'disable');
  document.getElementById('ground-use-plane').onclick=()=>groundCommand('use_plane');
  document.getElementById('ground-calibrate').onclick=()=>groundCommand('calibrate_zones');
  fetch('/native/obstacle/ground').then(async r=>{if(!r.ok)throw Error(await r.text());return r.json();}).then(v=>{
   if(!groundDirty)groundToggle.checked=v.enabled;
   groundSelection=new Set(v.calibration?.selected_cells||Object.keys(v.model?.zones||{}).map(Number));
   groundControl.textContent=(v.model_available?'已有本機地面模型；啟用前請確認頭部與站姿相同':'尚無本機地面模型，請使用平面預覽或選格校正')+reportText(v.calibration);
  }).catch(e=>groundControl.textContent=e.message);
 }
 poll();setInterval(poll,500);
})();
