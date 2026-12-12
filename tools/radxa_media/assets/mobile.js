(() => {
  'use strict';
  const $ = id => document.getElementById(id);
  const iconState = (id, label, active) => {
    const button=$(id); button.setAttribute('aria-label',label); button.title=label;
    button.setAttribute('aria-pressed',String(active));button.classList.toggle('active',active);
  };
  const note = text => { $('message').textContent = text; };
  let ws, nextId = 1, ready = false, headMode = false, assist = false;
  let mouthPointer=null,mouthSocket=null,mouthTimer=0;
  let cameraOn = false, recording = null, micStarting = false, busy = false, micEpoch = 0;
  let callEndedMessage = '';
  const sticks = {left:{pointer:null,x:0,y:0,keys:new Set()},right:{pointer:null,x:0,y:0,keys:new Set()}}, pending = new Map();
  const head = {neck_pitch:0, head_pitch:0, head_yaw:0, head_roll:0};
  let previousTwist = '', sentHead = JSON.stringify(head), lastState = 0;
  let stateStale = true, reconnectTimer = 0, reconnectAllowed = true;
  let cruiseSession = null;
  let robotPolicy = '', somaSending = false, somaReturning = false;
  let marchStartUntil = 0;
  let flamingoSending = false;
  let hopPending=false, hopSeen=false, hopReadyAt=0, hopRequestSerial=0;
  const shouldStopMarch = () => robotPolicy === 'march' || performance.now() < marchStartUntil;
  const zero = {vx:0, vy:0, vyaw:0};
  const policyLabels = {vertical_hop:'原地小跳中',flamingo_prepare:'單腳站立・準備移重心',flamingo_lift_left:'右腳支撐・左腳抬高',flamingo_hold_left:'右腳支撐・保持',flamingo_lower_left:'單腳站立・落腳',flamingo_handoff:'單腳站立・恢復站立',flamingo_fault:'單腳站立中止・請暫停',replica_hop_c7_ready:'C7 前跳・準備 3 秒',replica_hop_c7_trigger:'C7 前跳・起跳',replica_hop_c7_unwind:'C7 前跳・收尾',replica_hop_c7_recover:'C7 前跳・恢復站立',replica_hop_c1_ready:'C1 前跳・站姿準備',replica_hop_c1_trigger:'C1 前跳・起跳',replica_hop_c1_unwind:'C1 前跳・收尾',replica_hop_c1_recover:'C1 前跳・恢復站立',replica_hop_ready:'前跳・站姿準備',replica_hop_trigger:'前跳・起跳',replica_hop_unwind:'前跳・收尾',replica_hop_recover:'前跳・恢復站立',stand:'站姿',walk:'行走',sit:'坐姿',held:'待起立',march:'原地大踏步中',
    hs_capture_ready:'側傾修正・準備', hs_capture_roll:'側傾修正・原生前翻',
    hs_capture_entry:'側傾修正・等候判定', hs_capture_correct:'側傾修正已啟用',
    hs_capture_passthrough:'側傾超出範圍・沿用原動作', hs_capture_balance:'側傾修正結束・作者平衡',
    hs_capture_extended:'側傾修正倒立・五秒後續平衡',
    hs_sustain_ready:'五秒續平衡・準備', hs_sustain_roll:'五秒續平衡・原生前翻',
    hs_sustain_entry:'五秒續平衡・前段支撐', hs_sustain_late:'五秒續平衡・後段回中',
    hs_sustain_balance:'作者平衡・觀察至第五秒', hs_sustain_extended:'已通過五秒・持續平衡',
    hs_crown_ready:'後段回中・準備', hs_crown_roll:'後段回中・原生前翻', hs_crown_entry:'前段支撐', hs_crown_late:'後段交接窗', hs_crown_balance:'作者平衡', hs_brake_ready:'前翻準備', hs_brake_roll:'原生前滾翻', hs_brake_mix:'煞車版交接', hs_brake_support:'依狀態輔助', hs_brake_balance:'倒立平衡',
    hs_ready:'前翻準備', hs_roll:'前滾翻', hs_drive:'減速撐高', hs_handoff:'三拍交接', hs_balance:'倒立平衡',
    tumble:'側翻中',tumble_land:'側翻落地',soma_prepare:'SOMA 準備',soma_step:'SOMA 踏步',
    soma_bow:'SOMA 彎腰',soma_stand:'SOMA 收尾',soma_return:'返回行走',soma_handoff:'返回行走'};
  const handoffNames = {headstand_capture:'側傾修正倒立', headstand_sustain:'後段回中倒立＋五秒有條件續平衡', headstand_crown:'後段回中倒立', headstand:'原版三拍', headstand_brake:'狀態煞車'};
  let handoffRequest = null;
  function handoffReceipt(text, mismatch = false) {
    const tag = $('handoff-receipt');
    if (!tag) return;
    tag.hidden = false;
    tag.textContent = text;
    tag.classList.toggle('mismatch', mismatch);
  }
  function observedHandoff(policy) {
    if (!handoffRequest || handoffRequest.finished || handoffRequest.actual || !policy.startsWith('hs_')) return;
    const actual = policy.startsWith('hs_capture_') ? 'headstand_capture' : policy.startsWith('hs_sustain_') ? 'headstand_sustain' : policy.startsWith('hs_crown_') ? 'headstand_crown' : policy.startsWith('hs_brake_') ? 'headstand_brake' : 'headstand';
    clearTimeout(handoffRequest.timer);
    handoffRequest.actual = actual;
    const expected = handoffRequest.skill;
    const text = actual === expected ? '機身已執行・' + handoffNames[actual]
      : '選擇' + handoffNames[expected] + '，機身執行' + handoffNames[actual];
    handoffReceipt(text, actual !== expected);
  }
  async function startHandoff(skill) {
    if (!ready || stateStale || robotPolicy !== 'stand') {
      note('請先進入站姿並放開圓盤，再點選倒立。');
      return;
    }
    if (handoffRequest && !handoffRequest.actual && !handoffRequest.finished) return;
    const request = {skill, actual:null, finished:false};
    handoffRequest = request;
    if ($('more').open) $('more').close();
    handoffReceipt('等待機身回報・' + handoffNames[skill]);
    clearInput();
    request.timer = setTimeout(() => {
      if (handoffRequest === request && !request.actual) {
        request.finished = true;
        handoffReceipt(handoffNames[skill] + '・尚無執行回報');
      }
    }, 2500);
    if (!await action('robot.do', {skill}) && handoffRequest === request && !request.actual) {
      clearTimeout(request.timer);
      request.finished = true;
      handoffReceipt(handoffNames[skill] + '・未確認執行');
    }
  }
  function showPolicy(state, canControl = false) {
    const policy = state?.policy;
    const {fallen, limp} = state?.safety || {};
    $('mode').textContent = policy?.startsWith('hs_') && !limp ? policyLabels[policy] : fallen ? '已跌倒' : limp ? '已卸力' : (policyLabels[policy] || policy || '等待狀態');
    const hopping=policy === 'vertical_hop' || policy?.startsWith('replica_hop_');
    if(hopping){hopSeen=true;hopPending=false;hopReadyAt=0;}
    if(hopSeen && !hopping){hopSeen=false;hopPending=false;hopReadyAt=performance.now()+600;note(policy==='stand'?'前跳完成，站穩後可再跳。':'前跳已停止；扶穩並重新開始行走。');}
    for(const [id,label,prefix] of [['replica-hop','前跳原版','replica_hop_'],['replica-hop-c1','前跳 C1','replica_hop_c1_'],['vertical-hop','原地小跳','vertical_hop']]){
      const hopButton=$(id);
      const active=!!hopping && (id==='replica-hop' ? /^replica_hop_(ready|trigger|unwind|recover)$/.test(policy) : policy.startsWith(prefix));
      hopButton.disabled=!canControl || hopPending || performance.now()<hopReadyAt || policy!=='stand' || fallen || limp;
      hopButton.querySelector('span').textContent=active?label+'中':label;
      hopButton.classList.toggle('active',active);
      hopButton.setAttribute('aria-busy',String(active));
    }
    const flamingoActive = !!policy?.startsWith('flamingo_');
    const flamingoFault = policy === 'flamingo_fault';
    const flame = $('flamingo-test');
    flame.disabled = !canControl || flamingoSending || flamingoFault ||
      (!flamingoActive && (!['held','stand','walk'].includes(policy) || fallen || limp));
    flame.classList.toggle('active', flamingoActive);
    flame.setAttribute('aria-pressed', String(flamingoActive));
    flame.setAttribute('aria-busy', String(flamingoSending));
    flame.querySelector('span').textContent = flamingoFault ? '請暫停' : flamingoActive ? '提前落腳' : '單腳站立';
    flame.setAttribute('aria-label', flamingoActive ? '提前落腳' : '單腳站立：右腳支撐、左腳抬高');
    const marching = policy === 'march';
    if (!canControl || policy !== 'stand') marchStartUntil = 0;
    $('march').classList.toggle('active', marching);
    $('march').setAttribute('aria-pressed', String(marching));
    $('march').disabled = !canControl || (!marching && (policy !== 'stand' || fallen || limp));
    $('march').querySelector('span').textContent = marching || performance.now() < marchStartUntil ? '停止踏步' : '原地大踏步';
    document.querySelectorAll('[data-skill^="soma_"]').forEach(b => b.classList.toggle('active', b.dataset.skill === policy));
  }
  function call(method, params = {}) {
    if (!ready || ws?.readyState !== WebSocket.OPEN) return Promise.reject(Error('尚未取得控制連線，請按接管手動'));
    if (stateStale && !['hello','robot.subscribe','robot.health','robot.stop'].includes(method)
        && !(method==='robot.move' && Object.values(params).every(v=>v===0))) {
      return Promise.reject(Error('等待機器人狀態恢復，暫停動作'));
    }
    const id = nextId++;
    ws.send(JSON.stringify({jsonrpc:'2.0', id, method, params}));
    return new Promise((resolve, reject) => {
      const timeout = setTimeout(() => { pending.delete(id); reject(Error('指令回應逾時')); }, 4000);
      pending.set(id, {resolve, reject, timeout});
    });
  }
  async function action(method, params) {
    try {
      if ((busy || recording || micStarting) && method !== 'robot.stop') throw Error('請先結束手機語音');
      const result = await call(method, params);
      if (result.accepted === false || result.ok === false) throw Error(result.reason || result.error || '控制器拒絕動作');
      note(result.reason || '指令已送出');
      return true;
    } catch (error) { note(error.message); return false; }
  }
  async function post(path, data = {}) {
    const binary = data instanceof ArrayBuffer;
    const response = await fetch(path, {method:'POST', headers:{'Content-Type':binary?'application/octet-stream':'application/json','X-Duck-Mobile':'1'}, body:binary?data:JSON.stringify(data)});
    const text = await response.text();
    let result; try { result = JSON.parse(text); } catch { result = {error:text}; }
    if (!response.ok || result.ok === false) throw Error(result.error || result.message || '操作未完成');
    return result;
  }
  function clearInput(send = true) {
    stopMouth();
    for (const [side, state] of Object.entries(sticks)) {
      const pointer=state.pointer; state.pointer=null; state.x=state.y=0;state.keys.clear();
      const pad=$(side+'-pad');
      if(typeof pointer==='number' && pad.hasPointerCapture(pointer)) pad.releasePointerCapture(pointer);
      paintStick(side);
    }
    previousTwist = '';
    if (headMode) {
      head.head_pitch=head.head_yaw=0;
      if (send) sendHead();
    }
    if (send && ready) call('robot.move', zero).catch(() => {});
  }
  function sendHead() {
    const serialized=JSON.stringify(head);
    if (ready && !busy && !recording && !micStarting && serialized!==sentHead) {
      sentHead=serialized;call('robot.head', {...head}).catch(e=>note(e.message));
    }
  }
  function connect(retrying = false) {
    if (ws && [WebSocket.OPEN, WebSocket.CONNECTING].includes(ws.readyState)) return;
    clearTimeout(reconnectTimer); reconnectAllowed=true;
    const socket = ws = new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/ws`);
    let established=false;
    ws.onopen = async () => {
      if(ws!==socket)return socket.close();
      ready = true; stateStale=true; lastState=performance.now();
      try {
        await call('hello', {api_version:17});
        await call('robot.subscribe', {hz:5});
        established=true;
        $('link').textContent = stateStale?'● 等待狀態':'● 已連線';
        if (!callEndedMessage) note('先起立，再按開始行走；圓盤放開即停');
      } catch (error) { note(error.message); ws.close(); }
    };
    ws.onmessage = event => {
      if(ws!==socket)return;
      let msg; try { msg = JSON.parse(event.data); } catch { return; }
      if (msg.method === 'mobile.input_expired') {
        clearInput();
        note('操作訊號短暫逾時，已停止；請放開圓盤後重新操作');
        return;
      }
      if (msg.method === 'robot.state') {
        lastState = performance.now();
        if(stateStale) {
          stateStale=false; $('link').textContent='● 已連線';
          if (!callEndedMessage) note('狀態已更新；可重新操作圓盤');
        }
        const s = msg.params;
        robotPolicy = s.policy || '';
        observedHandoff(robotPolicy);
        if (!robotPolicy.startsWith('soma_')) somaReturning=false;
        showPolicy(s, true);
      }
      const p = pending.get(msg.id);
      if (p) { clearTimeout(p.timeout); pending.delete(msg.id); msg.error?p.reject(Error(msg.error.message)):p.resolve(msg.result || {}); }
      else if (msg.error) note(msg.error.message);
    };
    ws.onclose = event => {
      if(ws!==socket)return;
      const retry=(established || retrying) && reconnectAllowed && !document.hidden && [1006,1011,1012].includes(event.code);
      console.warn('Duck control closed', {code:event.code,reason:event.reason,stateAgeMs:Math.round(performance.now()-lastState)});
      ready = false; stateStale=true; clearInput(false); stopCamera(); endMic(false);
      showPolicy(null);
      for (const p of pending.values()) { clearTimeout(p.timeout); p.reject(Error('控制連線中斷')); }
      pending.clear(); $('link').textContent = '● 未連線';
      note(retry?'控制連線暫時中斷，正在重新連線；動作已停止':
        event.reason==='Input expired'?'操作訊號逾時，已停止；請按接管手動':
        '未取得控制連線；請關閉其他遙控頁或巡航，再按接管手動');
      if(retry)reconnectTimer=setTimeout(()=>{if(reconnectAllowed&&!document.hidden)connect(true);},1500);
    };
    ws.onerror = () => { $('link').textContent = '● 連線失敗'; };
  }
  function tick() {
    if (!ready || document.hidden || somaSending) return;
    if (performance.now()-lastState > 2500) {
      if(!stateStale) {
        clearInput(); stateStale=true;
        showPolicy(null);
        $('link').textContent='● 等待狀態';
        note(callEndedMessage || '狀態更新延遲，已暫停動作，正在等待恢復');
      }
      return;
    }
    if(stateStale)return;
    const left=sticks.left, right=sticks.right;
    const active=left.pointer!==null || right.pointer!==null;
    const speed = Number($('speed').value);
    const twist = {vx:-left.y*.3*speed, vy:-left.x*.3*speed, vyaw:headMode?0:-right.x*1.5*speed};
    // Native robot.move updates the command, but does not cancel a running clip.
    // Explicitly request its continuous return before sending manual input.
    const manualInput=Object.values(twist).some(v=>v!==0) || (headMode && (right.x!==0 || right.y!==0));
    if (robotPolicy.startsWith('soma_') && manualInput && !somaReturning) {
      somaReturning=true;
      call('robot.stop').catch(e=>{somaReturning=false;note(e.message);});
    }
    if (headMode && !busy && !recording && !micStarting) {
      head.head_pitch = -right.y;
      head.head_yaw = -right.x;
      sendHead();
    }
    const serialized = JSON.stringify(twist);
    if (active || serialized !== previousTwist) {
      previousTwist = serialized;
      call('robot.move', (busy || recording || micStarting)?zero:twist).catch(e=>note(e.message));
    }
  }
  function paintStick(side) {
    const pad=$(side+'-pad'), state=sticks[side], knob=pad.querySelector('.knob');
    const travel=(pad.clientWidth-knob.offsetWidth)/2-5;
    knob.style.transform=`translate(-50%,-50%) translate(${state.x*travel}px,${state.y*travel}px)`;
    pad.classList.toggle('active',state.pointer!==null);
    const horizontal=side==='left'?'側移':headMode?'左右看':'轉向', vertical=side==='left'?'前進':headMode?'抬頭':'上下無作用';
    pad.setAttribute('aria-description',`${horizontal} ${(-state.x).toFixed(2)}，${vertical} ${(side==='right'&&!headMode?0:-state.y).toFixed(2)}`);
  }
  for (const side of ['left','right']) {
    const pad=$(side+'-pad'), state=sticks[side];
    const update=e=>{
      const rect=pad.getBoundingClientRect(), knob=pad.querySelector('.knob');
      const radius=Math.max(1,(rect.width-knob.offsetWidth)/2-5);
      let x=(e.clientX-rect.left-rect.width/2)/radius, y=(e.clientY-rect.top-rect.height/2)/radius;
      const magnitude=Math.hypot(x,y), strength=Math.max(0,(Math.min(1,magnitude)-.08)/.92);
      state.x=magnitude?x/magnitude*strength:0;state.y=magnitude?y/magnitude*strength:0;
      paintStick(side);tick();
    };
    pad.addEventListener('pointerdown', e => {
      e.preventDefault();
      if (!ready || stateStale || busy || recording || micStarting || $('more').open || state.pointer!==null) return;
      state.pointer=e.pointerId;pad.setPointerCapture(e.pointerId);update(e);
    });
    pad.addEventListener('pointermove',e=>{if(state.pointer===e.pointerId){e.preventDefault();update(e);}});
    const end = e => {
      if (state.pointer!==e.pointerId) return;
      state.pointer=null;state.x=state.y=0;paintStick(side);tick();
    };
    for (const type of ['pointerup','pointercancel','lostpointercapture']) pad.addEventListener(type, end);
    const keys=state.keys;
    pad.addEventListener('keydown',e=>{
      if(!['ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.key))return;
      e.preventDefault();
      if(!ready || stateStale || busy || recording || micStarting || $('more').open || (state.pointer!==null && state.pointer!=='keyboard'))return;
      keys.add(e.key);state.pointer='keyboard';
      state.x=Number(keys.has('ArrowRight'))-Number(keys.has('ArrowLeft'));
      state.y=Number(keys.has('ArrowDown'))-Number(keys.has('ArrowUp'));
      const length=Math.max(1,Math.hypot(state.x,state.y));state.x/=length;state.y/=length;paintStick(side);tick();
    });
    pad.addEventListener('keyup',e=>{
      if(!keys.delete(e.key))return;
      state.x=Number(keys.has('ArrowRight'))-Number(keys.has('ArrowLeft'));
      state.y=Number(keys.has('ArrowDown'))-Number(keys.has('ArrowUp'));
      const length=Math.max(1,Math.hypot(state.x,state.y));state.x/=length;state.y/=length;
      if(!keys.size)state.pointer=null;paintStick(side);tick();
    });
    pad.addEventListener('blur',()=>{keys.clear();clearInput();});
  }
  setInterval(tick,100);
  for (const button of document.querySelectorAll('[data-rpc]')) button.onclick = () => action(button.dataset.rpc);
  async function stopMarch() {
    clearInput();
    await action('robot.stop');
    marchStartUntil = 0;
  }
  for (const button of document.querySelectorAll('[data-skill]')) button.onclick = async () => {
    if(['replica_hop','replica_hop_c1','replica_hop_c7','vertical_hop'].includes(button.dataset.skill)){
      if(!ready || stateStale || robotPolicy!=='stand' || hopPending || performance.now()<hopReadyAt)return;
      if($('more').open)$('more').close();
      const hopTicket=++hopRequestSerial;hopPending=true;for(const id of ['replica-hop','replica-hop-c1','vertical-hop'])$(id).disabled=true;
      try {
        if(busy || recording || micStarting)throw Error('請先結束手機語音');
        const health=await call('robot.health');
        if(!health.healthy || !health.imu?.ready)throw Error('等待感測器正常');
        clearInput(false);await call('robot.move',zero);
        const reply=await call('robot.do',{skill:button.dataset.skill});
        if(reply.accepted===false)throw Error(reply.reason || '前跳尚未啟用，請先站穩');
        note((button.dataset.skill==='vertical_hop'?'原地小跳':button.dataset.skill==='replica_hop_c7'?'C7 前跳':button.dataset.skill==='replica_hop_c1'?'C1 前跳':'原版前跳')+'已開始；按「停止」可中斷。');
        setTimeout(()=>{if(hopPending && hopTicket===hopRequestSerial){hopPending=false;note('未收到前跳執行回報；請保持站穩並回報。');}},2500);
      } catch(error){hopPending=false;note(error.message);}
      return;
    }
    if (button.dataset.skill === 'march') {
      if (!ready || stateStale) return;
      if (shouldStopMarch()) return stopMarch();
      if (robotPolicy !== 'stand') return;
      clearInput();
      // A second tap can arrive before the next 5 Hz policy frame.
      const deadline = marchStartUntil = performance.now() + 5000;
      button.querySelector('span').textContent = '停止踏步';
      if (!await action('robot.do', {skill:'march'}) && marchStartUntil === deadline) marchStartUntil = 0;
      return;
    }
    if (button.dataset.skill.startsWith('soma_')) {
      if (somaSending) return;
      somaSending=true;
      try {
        if (busy || recording || micStarting) throw Error('請先結束手機語音');
        if (!['stand','walk'].includes(robotPolicy) && !robotPolicy.startsWith('soma_')) throw Error('請先起立並開始行走，再選擇 SOMA 動作');
        clearInput(false); previousTwist=JSON.stringify(zero);
        await call('robot.move',zero);
        const settledHead=JSON.stringify(head);
        if (headMode && settledHead!==sentHead) {
          await call('robot.head',{...head}); sentHead=settledHead;
        }
        const result=await call('robot.do',{skill:button.dataset.skill});
        if (result.accepted===false || result.ok===false) throw Error(result.reason || 'SOMA 尚未啟用');
          somaReturning=false;
        $('more').close(); note(button.dataset.skill==='soma_step'?'SOMA R23 踏步已送出；停止或圓盤可接回手動':'SOMA v6 彎腰已送出（仍有晃動）');
      } catch(error) {note(error.message);} finally {somaSending=false;}
      return;
    }
    if (button.dataset.skill === 'headstand_capture' || button.dataset.skill === 'headstand_sustain' || button.dataset.skill === 'headstand_crown' || button.dataset.skill === 'headstand') return startHandoff(button.dataset.skill);
    if (button.dataset.skill==='tumble' && ready && !stateStale && robotPolicy!=='stand') {
      note('側翻需要穩定站姿。請先起立、開始行走，放開圓盤站穩後再點一次。');
      return;
    }
    clearInput(); action('robot.do', {skill:button.dataset.skill});
  };
  $('flamingo-test').onclick = async () => {
    if (flamingoSending || !ready || stateStale) return;
    flamingoSending = true;
    $('flamingo-test').disabled = true;
    try {
      if (busy || recording || micStarting) throw Error('請先結束手機語音');
      if ($('more').open) $('more').close();
      clearInput(false);
      await call('robot.move', zero);
      const result = await post('/api/flamingo', {operation:'toggle'});
      note(result.message);
    } catch (error) { note(error.message); }
    finally { flamingoSending = false; }
  };
  $('soma-return').onclick = () => {clearInput(); $('more').close(); action('robot.stop');};
  $('enable').onclick = () => action('robot.enable', {on:true,toggle:false});
  $('stand').onclick = () => {
    if (shouldStopMarch()) return stopMarch();
    clearInput();
    action('robot.enable', {on:false,toggle:false});
  };
  $('stop').onclick = async () => {
    endMic(false); stopCamera();
    if (ready && shouldStopMarch()) return stopMarch();
    clearInput();
    if (ready) action('robot.stop');
    // Stop autonomous owners before issuing the final native stop.
    try { await post('/api/takeover'); if (!ready) connect(); else await action('robot.stop'); note('已停止'); }
    catch(e) { action('robot.stop'); note('停止未確認：'+e.message); }
  };
  $('takeover').onclick = async () => {
    try { clearInput(); await post('/api/takeover'); connect(); note('已停止巡航，正在取得手動控制'); }
    catch(e) { note(e.message); }
  };
  $('head-reset').onclick = () => { for (const key in head) head[key]=0; $('neck').value=$('roll').value=0; action('robot.head', head); };
  $('head-mode').onclick = () => {
    clearInput(); headMode=!headMode;
    $('right-label').textContent=headMode?'頭部方向':'轉向';
    $('right-hint').textContent=headMode?'左右看 / 抬低頭 · 放開回正':'左右轉向 · 上下無作用';
    $('head-mode').textContent=headMode?'切回轉向':'頭部左右看';
  };
  $('extras').onclick = () => { clearInput(); $('more').showModal(); };
  $('close-more').onclick = () => $('more').close();
  function stopMouth() {
    mouthPointer=null;clearInterval(mouthTimer);mouthTimer=0;
    const socket=mouthSocket;mouthSocket=null;
    if(socket?.readyState===WebSocket.OPEN)socket.send(JSON.stringify({held:false}));
    if(socket && socket.readyState!==WebSocket.CLOSED)socket.close();
    $('mouth').classList.remove('active');$('mouth').textContent='按住長音';
  }
  function startMouth(pointer) {
    if(!ready || stateStale || busy || recording || micStarting) {note('請先接管手動控制，並等待狀態更新、結束其他語音');return;}
    if(mouthPointer!==null)return;
    clearInput();mouthPointer=pointer;
    const socket=mouthSocket=new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/mouth`);
    $('mouth').classList.add('active');$('mouth').textContent='放開結束';
    socket.onopen=()=>{
      if(mouthSocket!==socket || mouthPointer===null){socket.close();return;}
      const hold=()=>{if(socket.readyState===WebSocket.OPEN)socket.send(JSON.stringify({held:true}));};
      hold();mouthTimer=setInterval(hold,100);
    };
    socket.onmessage=e=>{try{const result=JSON.parse(e.data);if(result.ok===false){note(result.error);stopMouth();}}catch{}};
    socket.onclose=()=>{if(mouthSocket===socket)stopMouth();};
    socket.onerror=()=>{note('無法開始長音，請確認手動控制與音訊服務');stopMouth();};
  }
  $('mouth').addEventListener('pointerdown',e=>{e.preventDefault();startMouth(e.pointerId);if(mouthPointer===e.pointerId)$('mouth').setPointerCapture(e.pointerId);});
  for(const type of ['pointerup','pointercancel','lostpointercapture'])$('mouth').addEventListener(type,e=>{if(mouthPointer===e.pointerId)stopMouth();});
  $('mouth').addEventListener('keydown',e=>{if(['Space','Enter'].includes(e.code)){e.preventDefault();if(!e.repeat)startMouth('keyboard');}});
  $('mouth').addEventListener('keyup',e=>{if(['Space','Enter'].includes(e.code)){e.preventDefault();stopMouth();}});
  $('mouth').addEventListener('blur',stopMouth);
  $('more').addEventListener('close',stopMouth);
  $('relax').onclick = () => { if (confirm('卸力後小鴨可能跌倒，請先扶好。確定卸力？')) {clearInput(); action('robot.relax');} };
  $('neck').oninput = () => { head.neck_pitch=Number($('neck').value); action('robot.head',head); };
  $('roll').oninput = () => { head.head_roll=Number($('roll').value); action('robot.head',head); };
  async function voice(operation,data) { try { await post('/api/voice/'+operation,data); note('已送出'); } catch(e) {note(e.message);} }
  $('duck-voice').onclick = () => voice('wake');
  $('voice-stop').onclick = () => { endMic(false); voice('disable'); };
  $('describe').onclick = () => voice('describe');
  $('chirp').onclick = () => {stopMouth();action('robot.sound',{tag:'chirp'});};
  $('obstacle').onclick = async () => { assist=!assist; await voice('obstacle',{mode:assist?'assist':'monitor'}); };
  $('cruise').onclick = async () => {
    if(cruiseSession) { await post('/api/cruise/stop').catch(e=>note(e.message)); cruiseSession=null; $('cruise').textContent='自主巡航 60 秒'; return; }
    reconnectAllowed=false;clearTimeout(reconnectTimer);clearInput(); stopCamera();
    try { cruiseSession=await post('/api/cruise/start'); $('cruise').textContent='■ 停止巡航'; $('more').close(); note('自主巡航中，按接管手動可停止'); }
    catch(e) {note(e.message);}
  };
  setInterval(async()=>{
    if(!cruiseSession || document.hidden)return;
    try {await post('/api/cruise/heartbeat',cruiseSession);}
    catch(e){cruiseSession=null; $('cruise').textContent='自主巡航 60 秒';note('巡航已結束：'+e.message);}
  },650);
  function stopCamera() {
    $('video').removeAttribute('src'); $('video').hidden=true;
    $('camera-idle').hidden=false; $('camera-idle').style.display='';
    cameraOn=false; iconState('camera','開啟相機',false); $('cam-status').textContent='待機';
  }
  $('camera').onclick = () => {
    if (cameraOn) return stopCamera();
    cameraOn=true; $('video').hidden=false; $('camera-idle').style.display='none';
    $('video').src='/camera.mjpg?t='+Date.now(); iconState('camera','關閉相機',true);
    $('cam-status').textContent='LIVE';
  };
  $('video').onerror = () => { stopCamera(); note('相機串流結束或暫時無法開啟，可再次開啟'); };
  $('camera-fit').onclick = () => {
    const contain=$('video').classList.toggle('contain');
    iconState('camera-fit',contain?'填滿中央':'顯示完整畫面',contain);
  };
  $('fullscreen').onclick = async () => {
    try { if (document.fullscreenElement) await document.exitFullscreen(); else await document.documentElement.requestFullscreen(); }
    catch { note('此瀏覽器不支援全螢幕，可將手機橫放使用'); }
  };
  function resetMic() {
    iconState('mic','開始通話',false);
    $('call-interrupt').hidden=true;$('duck-mirror').disabled=false;
  }
  async function endMic() {
    micEpoch++;
    const r=recording; recording=null;
    resetMic();
    await r?.stop();
  }
  $('call-interrupt').onclick=()=>recording?.interrupt();
  $('mic').onclick = async () => {
    if(recording) return endMic();
    if(busy || micStarting) return;
    if(!window.isSecureContext || !navigator.mediaDevices?.getUserMedia) {
      $('mic-help').hidden=false; $('mic-help').textContent='手機麥克風需要 HTTPS。請開啟安全連線，並先信任 Duck 憑證。';
      const cert=document.createElement('a');cert.href='/duck-mobile-ca.crt';cert.textContent=' 下載 Duck 憑證';$('mic-help').append(cert);
      const a=document.createElement('a'); a.href=`https://${location.hostname}:8443/`; a.textContent=' 開啟 HTTPS 遙控器'; $('mic-help').append(a); return;
    }
    if(!ready)return note('請先接管手動控制');
    micStarting=true; const epoch=++micEpoch; clearInput();
    callEndedMessage='';
    const call=new DuckCall({mirror:$('duck-mirror').checked,note:text=>{
      if(call.closed)callEndedMessage=text;
      note(text);
    },ended:()=>{
      if(recording===call){recording=null;resetMic();}
    }});
    recording=call;$('duck-mirror').disabled=true;$('mic-help').hidden=true;
    iconState('mic','結束通話',true);
    try {
      // The gateway already requires board capture disabled; backend owns its
      // sound lock before changing the runtime. Keep start inside this gesture.
      await call.start();
      if(epoch!==micEpoch)return call.stop();
      $('call-interrupt').hidden=false;
    } catch(e) { if(recording===call){recording=null;resetMic();}note(e.message || '無法開始通話'); }
    finally {micStarting=false;}
  };
  function suspend() {
    reconnectAllowed=false;clearTimeout(reconnectTimer);
    clearInput(); stopCamera(); endMic(false); ws?.close();
    if(cruiseSession)fetch('/api/cruise/stop',{method:'POST',keepalive:true,headers:{'X-Duck-Mobile':'1','Content-Type':'application/json'},body:'{}'}).catch(()=>{});
    cruiseSession=null;
  }
  document.addEventListener('visibilitychange',()=>{if(document.hidden)suspend();});
  addEventListener('pagehide',suspend);
  addEventListener('blur',()=>clearInput());
  addEventListener('resize',()=>clearInput());
  let distanceExpiry;
  function showDistance(result) {
    clearTimeout(distanceExpiry);
    const obstacle=result?.autod?.obstacle_safety;
    const raw=obstacle?.front_gap_m;
    const distance=raw*100;
    const valid=obstacle?.fresh===true && typeof raw==='number' && Number.isFinite(distance) && distance>=0;
    const label=$('distance');
    label.textContent=valid?`障礙 ${Math.round(distance)} cm`:'障礙 —';
    label.dataset.level=valid?(distance<=obstacle.stop_m*100?'blocked':'clear'):'unknown';
    label.title='巡航前方淨距（ToF・地面校正過濾）';
    if(!valid)label.title+=' · 暫無有效距離';
    if(valid)distanceExpiry=setTimeout(()=>showDistance(null),2000);
  }
  async function refresh() {
    if(!document.hidden) {
      try {
        const result=await fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(1800)}).then(r=>{if(!r.ok)throw Error('status');return r.json();});
        showDistance(result);
        if (!ready || stateStale) {
          const sample = result.autod?.telemetry_diagnostic;
          showPolicy(Number.isFinite(sample?.raw_age_s) && sample.raw_age_s < 2.5 ? sample : null);
        }
        const temp=result.voice?.radxa_motion?.board_temp_c;
        $('temperature').textContent=Number.isFinite(temp)?temp.toFixed(1)+' °C':'— °C';
        if(result.autod?.active) {$('mode').textContent='自主巡航中'; clearInput();}
        if(ready) {
          const health=await call('robot.health');
          if(health.battery)$('battery').textContent=Math.round(health.battery.percent)+'%';
        }
      } catch {
        showDistance(null);
        if (!ready || stateStale) showPolicy(null);
      }
    }
    setTimeout(refresh,700);
  }
  connect(); refresh();
})();
