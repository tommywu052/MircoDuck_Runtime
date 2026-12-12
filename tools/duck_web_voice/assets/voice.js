/* Browser owns microphone, audible playback clock, and expressive overlays. */
(()=>{
  'use strict';
  const el=id=>document.getElementById(id),motion=new DuckVoiceCore.VoiceMotion();
  let socket=null,ctx=null,stream=null,mic=null,input=null,analyser=null,silent=null;
  let ready=false,connecting=false,muted=false,generation=0,session=0,lastRole='';
  let player=null,blockedGeneration=null,pcmProbe=null,toolIds=new Set(),lastStatus=null;
  let soundTicket=0;
  let cameraMode=false;
  const cameraTimeline=new DuckVoiceCore.CameraPlaybackTimeline();
  const cameraSelected=()=>el('voice-source')?.value==='camera';
  let melodyAbort=null;
  let speechFx=null,soundCache=new Map(),localSoundId=0;
  const speechStyle=new DuckVoiceCore.SpeechStyle();
  const soundNames={chirp:'短叫',greet:'招呼',coo:'咕咕',inquire:'詢問',peck:'啄食',alarm:'警叫',wheee:'拉長叫聲',sing:'Wistful',little_bee:'小蜜蜂',two_tigers:'兩隻老虎'};
  const songSounds={wistful:'sing',little_bee:'little_bee',two_tigers:'two_tigers'};
  const log=el('voice-log');
  function entry(role,text,delta=false){
    log.querySelector('.voice-placeholder')?.remove();
    let p=delta&&lastRole===role?log.lastElementChild:null;
    if(!p){p=document.createElement('p');p.className=role;p.textContent=({user:cameraMode?'參考轉寫：':'你：',assistant:'Duck：',action:'動作：',error:'提示：',system:'狀態：'})[role]||'';log.append(p);}
    p.textContent+=text;lastRole=role;
    while(log.children.length>60)log.firstChild.remove();log.scrollTop=log.scrollHeight;
  }
  function state(text,error=false){el('voice-state').textContent=text;el('voice-state').dataset.error=String(error);}
  function send(data){if(socket?.readyState===WebSocket.OPEN)socket.send(JSON.stringify(data));}
  function buttons(){
    el('voice-connect').disabled=connecting||ready;
    for(const id of ['voice-mute','voice-interrupt','voice-text','voice-send'])el(id).disabled=!ready;
    el('voice-disconnect').disabled=!connecting&&!ready;
    el('voice-mute').textContent=muted?'恢復收音':'暫停收音';
    el('voice-wake').hidden=!cameraSelected();el('voice-wake').disabled=connecting;
    el('voice-camera-describe').hidden=!cameraSelected();el('voice-camera-describe').disabled=connecting;
    el('voice-image-state').hidden=!cameraSelected();
    if(cameraMode){el('voice-text').disabled=true;el('voice-send').disabled=true;}
  }
  function stopAudio(truncate=true){
    cameraTimeline.clear();
    ++soundTicket;
    melodyAbort?.abort();melodyAbort=null;
    speechStyle.reset();
    const truncations=player?.stop()||[];
    if(truncate)truncations.filter(t=>!t.item_id?.startsWith('local-sound-')).forEach(send);
    motion.setSpeech(0,false);
    motion.setTalking(0,false);
  }
  async function ensureAudio(){
    if(!ctx){
      ctx=new AudioContext();
      analyser=ctx.createAnalyser();analyser.fftSize=1024;analyser.connect(ctx.destination);
      pcmProbe=new Float32Array(analyser.fftSize);player=new DuckVoiceCore.PlaybackQueue(ctx,analyser);
      const high=ctx.createBiquadFilter(),nasal=ctx.createBiquadFilter(),shape=ctx.createWaveShaper();
      const modulation=ctx.createGain(),depth=ctx.createGain(),oscillator=ctx.createOscillator();
      high.type='highpass';nasal.type='peaking';nasal.Q.value=1.4;
      oscillator.frequency.value=32;oscillator.connect(depth);depth.connect(modulation.gain);
      high.connect(nasal);nasal.connect(shape);shape.connect(modulation);modulation.connect(analyser);
      speechFx={input:high,high,nasal,shape,modulation,depth,oscillator,nodes:[high,nasal,shape,modulation,depth,oscillator]};
      applyCartoonStrength();oscillator.start();
    }
    await ctx.resume();return ctx;
  }
  function applyCartoonStrength(){
    if(!speechFx)return;
    const p=DuckVoiceCore.cartoonProfile(+el('voice-cartoon-strength').value),f=speechFx;
    f.high.frequency.value=p.high;f.nasal.frequency.value=p.nasal;f.nasal.gain.value=p.gain;
    f.shape.curve=Float32Array.from({length:513},(_,i)=>Math.tanh((i/256-1)*p.drive)/Math.tanh(p.drive)*.8);
    f.depth.gain.value=p.depth;f.modulation.gain.value=1-p.depth;
  }
  async function loadSound(name,audioCtx){
    if(!Object.hasOwn(soundNames,name))throw Error('不支援的鴨子音效。');
    if(soundCache.has(name))return soundCache.get(name);
    const response=await fetch(`/voice/sounds/${name}.wav`);
    if(!response.ok)throw Error('鴨子音效載入失敗，請重新整理網頁。');
    const buffer=await audioCtx.decodeAudioData(await response.arrayBuffer());
    for(let c=0;c<buffer.numberOfChannels;c++){const samples=buffer.getChannelData(c);for(let i=0;i<samples.length;i++)samples[i]*=.25;}
    if(ctx===audioCtx)soundCache.set(name,buffer);
    return buffer;
  }
  async function playSound(name){
    if(cameraSelected())return cameraAction({action:'sound',sound:name});
    stopAudio();motion.mouth=null;
    const ticket=soundTicket,audioCtx=await ensureAudio(),buffer=await loadSound(name,audioCtx);
    if(ticket!==soundTicket||ctx!==audioCtx)throw Error('音效已取消。');
    if(!player.enqueue(buffer,'local-sound-'+(++localSoundId)))throw Error('音效播放佇列已滿。');
    return {ok:true,state:'scheduled',sound:name,duration_s:buffer.duration,
      mouth_enabled:motion.allowed&&!!lastStatus&&(lastStatus.enabled||lastStatus.mode==='shadow'),
      message:'原版合成音由手機／電腦播放；嘴型依動作開關與控制器狀態執行。'};
  }
  async function playGenerated(args){
    if(cameraSelected())return cameraAction(args);
    stopAudio();motion.mouth=null;
    const ticket=soundTicket,audioCtx=await ensureAudio();
    if(ticket!==soundTicket||ctx!==audioCtx)throw Error('旋律已取消。');
    const abort=new AbortController();melodyAbort=abort;
    state('正在合成近似旋律…');
    try{
      const response=await fetch('/voice/melody',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify(args),signal:abort.signal});
      if(!response.ok)throw Error((await response.json()).error||'旋律合成失敗。');
      const buffer=await audioCtx.decodeAudioData(await response.arrayBuffer());
      if(ticket!==soundTicket||ctx!==audioCtx)throw Error('旋律已取消。');
      if(buffer.duration>5.1||buffer.duration<3)throw Error('旋律長度不符合3至5秒限制。');
      for(let c=0;c<buffer.numberOfChannels;c++){
        const samples=buffer.getChannelData(c);for(let i=0;i<samples.length;i++)samples[i]*=.25;
      }
      if(!player.enqueue(buffer,'local-sound-'+(++localSoundId)))throw Error('旋律播放佇列已滿。');
      return {ok:true,state:'scheduled',song:'generated',title:args.title+'（模型近似旋律）',
        duration_s:buffer.duration,approximate:true,message:'模型近似的3至5秒片段，沒有搜尋或核對原曲；由本機鴨聲合成器播放。'};
    }catch(e){if(e.name==='AbortError')throw Error('旋律已取消。');throw e;}
    finally{
      if(melodyAbort===abort)melodyAbort=null;
      if(ticket===soundTicket&&ready)state(muted?'收音暫停':'正在聆聽');
    }
  }
  function cancelMotion(reason='手動操作接管'){motion.cancel(reason);window.DuckWeb?.sendCommand();}
  // Observe the existing command transport; do not create a second heartbeat.
  const originalRequest=DuckHeartbeat.prototype.request;
  DuckHeartbeat.prototype.request=async function(path,body,...rest){
    const report=path==='command'&&body?.twist.some(v=>v!==0)?motion.drive:null;
    try{const result=await originalRequest.call(this,path,body,...rest);motion.commandResult(report,result);return result;}
    catch(e){motion.commandResult(report,null,e.message);throw e;}
  };
  function play(data){
    if(!ctx||!player||data.generation!==generation||blockedGeneration===generation)return;
    const raw=atob(data.audio);if(raw.length%2)return;
    const mode=el('voice-style').value;
    const extra=speechStyle.step(data.item_id,raw.length/48000,mode,el('voice-interjections').checked);
    if(extra&&soundCache.has(extra))player.enqueue(soundCache.get(extra),'local-sound-'+(++localSoundId));
    if(mode==='duck')return; // No human PCM reaches the output. Transcript is still displayed.
    const bytes=Uint8Array.from(raw,c=>c.charCodeAt(0)),view=new DataView(bytes.buffer);
    const audio=ctx.createBuffer(1,raw.length/2,24000),out=audio.getChannelData(0);
    for(let i=0;i<out.length;i++)out[i]=view.getInt16(i*2,true)/32768;
    const options=mode==='cartoon'?{rate:DuckVoiceCore.cartoonProfile(+el('voice-cartoon-strength').value).rate,output:speechFx.input}:{};
    if(!player.enqueue(audio,data.item_id,data.content_index||0,options)){
      blockedGeneration=generation;stopAudio();send({type:'cancel'});
      entry('error','收到異常大量的待播音訊，已停止回覆；請重新提問。');
    }
  }
  async function runTool(args){
    const a=args.action;
    if(a==='sing'){
      const song=args.song??'wistful';
      if(song==='generated')return playGenerated(args);
      if(!Object.hasOwn(songSounds,song))throw Error('這首歌尚未加入曲庫。');
      return {...await playSound(songSounds[song]),song,title:soundNames[songSounds[song]]};
    }
    if(a==='sound')return playSound(args.sound||'chirp');
    if(a==='status')return {ok:true,mode:lastStatus?.mode,enabled:lastStatus?.enabled,
      active_model:lastStatus?.active_model,voice_actions:motion.allowed,age_ms:Math.round(performance.now()-motion.statusAt)};
    if(a==='stop'){
      stopAudio();
      cancelMotion();window.DuckWeb.zero();
      return {ok:true,state:'requested',message:'移動歸零與語音軌跡停止；平衡／已啟動技能仍依控制器執行。需要卸力請按 Torque off。'};
    }
    if(['look','nod','shake','tilt','move','mouth'].includes(a)){
      if(a==='move'&&window.DuckWeb.getMotion().some(v=>v!==0))throw Error('請先放開搖桿或移動按鍵。');
      const result=motion.schedule(args);
      if(a==='move'){
        const report=motion.lastDrive,deadline=performance.now()+600;
        window.DuckWeb.sendCommand();
        while(!report.accepted&&!report.reason&&!report.error&&performance.now()<deadline)await new Promise(resolve=>setTimeout(resolve,20));
        if(report.error||(!report.accepted&&report.reason))throw Error(report.error||report.reason);
        return {...result,state:report.accepted?'controller_accepted':'unconfirmed',
          controller_accepted:report.accepted>0,message:report.accepted?`控制器已接受速度命令；${result.steps===null?'按秒數執行':result.steps+'步換算為'+result.duration_s+'秒'}，不代表已確認實際位移。`:'尚未確認控制器接受，請看移動診斷；不要自動重試。'};
      }
      return result;
    }
    const s=motion.ready();
    if(['sit','stand','pick','roulade'].includes(a)&&s.mode==='hold')throw Error('請先手動啟用行走或預覽。');
    let path,body;
    if(['sit','stand'].includes(a)){path='sitstand';body={posture:a};}
    else if(['pick','roulade'].includes(a)){path=a;body={};}
    else if(['walk','hold'].includes(a)){
      if(s.mode==='shadow')throw Error('預覽期間不允許語音上力，請手動選擇模式。');
      path='mode';body={mode:a==='walk'?'policy':'hold'};
    }else throw Error('不支援的 Duck 動作。');
    cancelMotion();window.DuckWeb.zero();
    const r=await window.DuckWeb.post(path,body);
    return {...r,ok:true,state:'accepted',preview:s.mode==='shadow',message:'控制器已接受，尚未確認動作完成。'};
  }
  window.DuckVoice={
    merge:cmd=>motion.merge(cmd),
    updateStatus:s=>{
      motion.clientId=window.DuckWeb?.getClientId?.();
      motion.updateStatus(s);lastStatus=s;
      el('voice-motion-state').textContent=!motion.allowed?'動作關閉 · 可先純對話':s.mode==='shadow'?'不上力預覽 · 語音僅更新目標':s.mode==='hold'?'固定站姿 · 可動嘴巴，頭部微晃暫停':s.enabled?'動作已開啟 · Duck 實機執行':'等待手動啟用站立／行走';
    }
  };
  async function handle(data,mySession){
    if(mySession!==session)return;
    if(data.type==='ready'){ready=true;connecting=false;if(data.camera){generation=data.generation;applyCameraOptions(data);cameraOptions();}state(cameraMode?'頭部相機已連線':'正在聆聽');buttons();}
    else if(data.type==='camera_options'&&cameraMode){applyCameraOptions(data);}
    else if(data.type==='camera_playback'&&cameraMode&&data.generation===generation){cameraTimeline.append(data);}
    else if(data.type==='audio')play(data);
    else if(data.type==='interrupt'){
      generation=data.generation;cancelMotion('偵測到插話或新訊息');stopAudio();lastRole='';state(muted?'收音暫停':'正在聆聽');
    }else if(data.type==='transcript')entry(data.role,data.text,!!data.delta);
    else if(data.type==='error'){state(data.text,true);entry('error',data.text);}
    else if(data.type==='tool_error'&&data.generation===generation)entry('error',data.text);
    else if(data.type==='tool'){
      let result;
      try{
        if(!ready||data.generation!==generation||toolIds.has(data.id)||Date.now()>data.expires_at)throw Error('已過期或重複的語音動作。');
        toolIds.add(data.id);if(toolIds.size>256)throw Error('請重新連線後再操作。');
        result=await runTool(data.args);
      }catch(e){result={ok:false,error:e.message};}
        if(mySession===session){send({type:'tool_result',id:data.id,result});entry('action',result.ok?`${data.args.action} · ${result.title?result.title+' · ':''}${result.preview?'不上力預覽':result.state||'狀態查詢'}${result.twist?' · 速度 '+result.twist.map(v=>v.toFixed(3)).join(' / ')+` · ${result.steps===null?'':result.steps+'步換算 '} ${result.duration_s} 秒`:''}`:`未執行：${result.error}`);}
    }
  }
  async function disconnect(message='對話已結束'){
    ++session;ready=false;connecting=false;stopAudio();cancelMotion('語音連線結束');
    const old=socket;socket=null;if(old){old.onclose=null;old.close();}
    stream?.getTracks().forEach(track=>track.stop());stream=null;
    mic?.disconnect();input?.disconnect();silent?.disconnect();analyser?.disconnect();mic=input=silent=analyser=null;
    speechFx?.oscillator.stop();speechFx?.nodes.forEach(n=>n.disconnect());speechFx=null;soundCache.clear();
    const oldCtx=ctx;ctx=null;player=null;muted=false;state(message);buttons();
    if(oldCtx)await oldCtx.close().catch(()=>{});
  }
  async function connect(){
    if(cameraSelected())return connectCamera();
    cameraMode=false;
    if(connecting||ready)return;
    if(!window.isSecureContext||!navigator.mediaDevices?.getUserMedia){state('請從 localhost 或 HTTPS 開啟，瀏覽器才允許收音。',true);return;}
    connecting=true;const mySession=++session;buttons();state('等待麥克風權限…');
    try{
      // Resume inside the button gesture so iPhone Safari can unlock playback.
      const audioCtx=await ensureAudio();
      const config=await fetch('/voice/config').then(r=>r.json());
      if(mySession!==session)return;
      if(!config.configured)throw Error('語音服務尚未設定，請在伺服器端設定 Azure 連線。');
      await Promise.all(['chirp','greet','coo','inquire'].map(name=>loadSound(name,audioCtx)));
      if(mySession!==session)return;
      const captured=await navigator.mediaDevices.getUserMedia({audio:{echoCancellation:true,noiseSuppression:true,autoGainControl:true,channelCount:1},video:false});
      if(mySession!==session){captured.getTracks().forEach(t=>t.stop());await audioCtx.close().catch(()=>{});return;}
      stream=captured;
      await audioCtx.audioWorklet.addModule('/voice/mic-worklet.js');
      if(mySession!==session)return;
      input=ctx.createMediaStreamSource(stream);mic=new AudioWorkletNode(ctx,'duck-mic');
      silent=ctx.createGain();silent.gain.value=0;input.connect(mic);mic.connect(silent);silent.connect(ctx.destination);
      mic.port.onmessage=e=>{if(ready&&!muted&&socket?.readyState===WebSocket.OPEN){
        if(socket.bufferedAmount>96000){disconnect('網路上傳壅塞，已停止對話。');return;}socket.send(e.data);
      }};
      socket=new WebSocket((location.protocol==='https:'?'wss://':'ws://')+location.host+'/voice/ws');
      generation=0;blockedGeneration=null;toolIds.clear();muted=false;state('連接語音服務…');
      socket.onmessage=e=>{try{handle(JSON.parse(e.data),mySession).catch(()=>disconnect('語音事件處理失敗。'));}catch(_){disconnect('語音資料格式錯誤。');}};
      socket.onclose=()=>{if(mySession===session)disconnect('語音連線已中斷');};
      socket.onerror=()=>state('語音服務無法連線',true);
      const timer=setTimeout(()=>{if(mySession===session&&!ready)disconnect('連線逾時，請重試。');},15000);
      socket.addEventListener('close',()=>clearTimeout(timer),{once:true});
      el('voice-note').textContent='已啟用瀏覽器回音消除；說話時可插話。結束對話會釋放麥克風。';
    }catch(e){if(mySession===session){await disconnect();state(e.name==='NotAllowedError'?'麥克風權限未開啟。':e.message,true);}}
  }
  el('voice-connect').onclick=connect;
  el('voice-wake').onclick=()=>{if(cameraMode&&ready){muted=false;send({type:'wake'});buttons();}else connect();};
  el('voice-disconnect').onclick=()=>{if(cameraMode)send({type:'sleep'});disconnect();};
  el('voice-mute').onclick=()=>{muted=!muted;if(cameraMode)send({type:muted?'disable':'wake'});else stream?.getAudioTracks().forEach(t=>t.enabled=!muted);buttons();state(muted?'收音暫停':'正在聆聽');};
  el('voice-interrupt').onclick=()=>{blockedGeneration=generation;stopAudio();cancelMotion('使用者打斷');send({type:'cancel'});};
  el('voice-actions').onchange=e=>{motion.setAllowed(e.target.checked);renderHeadStatus(performance.now(),true);if(lastStatus)window.DuckVoice.updateStatus(lastStatus);window.DuckWeb?.sendCommand();cameraOptions();};
  el('voice-lips').onchange=()=>motion.setSpeech(0,false);
  el('voice-talking-head').onchange=()=>{motion.talkingHeadEnabled=el('voice-talking-head').checked;motion.resetTalking();saveOptions();window.DuckWeb?.sendCommand();};
  el('voice-style').onchange=()=>{blockedGeneration=generation;stopAudio();send({type:'cancel'});saveOptions();};
  el('voice-interjections').onchange=saveOptions;
  el('voice-cartoon-strength').onchange=()=>{blockedGeneration=generation;stopAudio();send({type:'cancel'});applyCartoonStrength();saveOptions();};
  el('voice-step-seconds').onchange=()=>{
    cancelMotion('每步秒數已調整');
    motion.stepSeconds=DuckVoiceCore.clamp(+el('voice-step-seconds').value,.2,1);
    el('voice-step-seconds').value=motion.stepSeconds;saveOptions();
  };
  el('voice-move-scale').onchange=()=>{cancelMotion('移動強度已切換');motion.moveScale=el('voice-move-scale').value;saveOptions();};
  function saveOptions(){try{localStorage.setItem('duck-voice-options',JSON.stringify({style:el('voice-style').value,interjections:el('voice-interjections').checked,scale:el('voice-move-scale').value,strength:+el('voice-cartoon-strength').value,stepSeconds:motion.stepSeconds,talkingHead:el('voice-talking-head').checked}));}catch(_){}cameraOptions();}
  function applyCameraOptions(data){
    if(['human','cartoon','duck'].includes(data.style))el('voice-style').value=data.style;
    if([1,2,3].includes(data.strength))el('voice-cartoon-strength').value=String(data.strength);
    if(typeof data.interjections==='boolean')el('voice-interjections').checked=data.interjections;
  }
  function cameraOptions(){if(cameraMode&&ready)send({type:'options',style:el('voice-style').value,strength:+el('voice-cartoon-strength').value,interjections:el('voice-interjections').checked,actions:el('voice-actions').checked});}
  async function connectCamera(wake=true){
    if(ready||connecting)return;
    cameraMode=true;connecting=true;muted=false;blockedGeneration=null;toolIds.clear();const mySession=++session;buttons();state('連接頭部相機…');
    try{
      await new Promise((resolve,reject)=>{
        socket=new WebSocket((location.protocol==='https:'?'wss://':'ws://')+location.host+'/voice/camera/control');
        const timer=setTimeout(()=>reject(Error('相機控制連線逾時')),10000);
        socket.onmessage=e=>{
          try{const data=JSON.parse(e.data);handle(data,mySession).catch(()=>disconnect('相機事件處理失敗'));
            if(data.type==='ready'){clearTimeout(timer);if(wake)send({type:'wake'});resolve();}
          }catch(_){reject(Error('相機資料格式錯誤'));}
        };
        socket.onclose=()=>{clearTimeout(timer);if(mySession===session){reject(Error('相機控制頁連線中斷或已有其他控制頁'));disconnect('相機控制頁已離線；頭部對話仍可運作');}};
        socket.onerror=()=>reject(Error('無法連接頭部相機控制服務'));
      });
      el('voice-note').textContent='聲音由頭部麥克風與喇叭處理；本頁沿用原有控制權執行動作。嘴型按送往板端的音量估算同步。參考轉寫不代表 Realtime 聽到的精確內容。';
    }catch(e){if(mySession===session){await disconnect();state(e.message,true);}}
  }
  async function cameraAction(args){
    if(!ready)await connectCamera(false);
    if(!ready)throw Error('請先連接頭部相機模式');
    // Song preview names are not sound enum values.
    if(args.action==='sound'&&['little_bee','two_tigers','sing'].includes(args.sound))args={action:'sing',song:args.sound==='sing'?'wistful':args.sound};
    send({type:'local_action',args});return {ok:true,state:'requested',message:'已要求頭部喇叭播放'};
  }
  el('voice-camera-describe').onclick=async()=>{
    if(!ready)await connectCamera(false);
    if(ready)send({type:'describe'});
  };
  try{if(localStorage.getItem('duck-voice-source')==='camera')el('voice-source').value='camera';}catch(_){}
  el('voice-source').onchange=async()=>{if(cameraMode)send({type:'sleep'});await disconnect('對話裝置已切換，按開始對話連接');cameraMode=cameraSelected();buttons();try{localStorage.setItem('duck-voice-source',el('voice-source').value);}catch(_){}};
  try{
    const options=JSON.parse(localStorage.getItem('duck-voice-options')||'{}');
    if(['human','cartoon','duck'].includes(options.style))el('voice-style').value=options.style;
    if(typeof options.interjections==='boolean')el('voice-interjections').checked=options.interjections;
    if(typeof options.talkingHead==='boolean')el('voice-talking-head').checked=options.talkingHead;
    if(['gentle','standard'].includes(options.scale))el('voice-move-scale').value=options.scale;
    if([1,2,3].includes(options.strength))el('voice-cartoon-strength').value=options.strength;
    if(Number.isFinite(options.stepSeconds)&&options.stepSeconds>=.2&&options.stepSeconds<=1)el('voice-step-seconds').value=options.stepSeconds;
  }catch(_){}
  motion.moveScale=el('voice-move-scale').value;
  motion.stepSeconds=+el('voice-step-seconds').value;
  motion.talkingHeadEnabled=el('voice-talking-head').checked;
  el('voice-diagnostics').onclick=()=>{
    const data={at:new Date().toISOString(),moves:motion.driveReports,head:{state:motion.talkState,command:motion.headCommand,offset:motion.talkHead},status:lastStatus};
    const url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json'}));
    const link=document.createElement('a');link.href=url;link.download='duck-voice-movement.json';link.click();setTimeout(()=>URL.revokeObjectURL(url),1000);
  };
  document.querySelectorAll('[data-duck-sound]').forEach(button=>button.onclick=()=>{
    blockedGeneration=generation;
    playSound(button.dataset.duckSound).then(()=>entry('action',soundNames[button.dataset.duckSound]+(cameraSelected()?' · 已要求頭部播放':' · 本機播放'))).catch(e=>entry('error',e.message));
  });
  el('voice-sound-stop').onclick=()=>{blockedGeneration=generation;stopAudio();cancelMotion();window.DuckWeb?.zero();send({type:'cancel'});};
  el('voice-text-form').onsubmit=e=>{e.preventDefault();const text=el('voice-text').value.trim();if(!text||!ready)return;
    blockedGeneration=generation;stopAudio();cancelMotion();entry('user',text);send({type:'text',text});el('voice-text').value='';};
  // Manual input wins, while voice-panel inputs never leak into W/A/S/D controls.
  document.addEventListener('pointerdown',e=>{if(!e.target.closest('#voice-panel'))cancelMotion();},true);
  window.addEventListener('keydown',e=>{if(!e.target.closest('input,textarea,select,[contenteditable]')&&('wasdqe '.includes(e.key.toLowerCase())||e.key==='Escape'))cancelMotion();},true);
  window.addEventListener('blur',()=>cancelMotion('視窗失去焦點'));
  document.addEventListener('visibilitychange',()=>{if(document.hidden)disconnect(cameraMode?'控制頁已切到背景；頭部對話仍可使用':'頁面已切到背景，對話停止');});
  window.addEventListener('pagehide',()=>{stopAudio(false);motion.cancel();stream?.getTracks().forEach(t=>t.stop());socket?.close();});
  let headStatusAt=-Infinity;
  function setText(node,text){if(node.textContent!==text)node.textContent=text;}
  function renderHeadStatus(now,force=false){
    // Playback/motion still run at 40 ms. Diagnostics need no DOM writes at that
    // rate; keep the conversation layout steady and update only visible values.
    if(!force&&now-headStatusAt<500)return;
    headStatusAt=now;
    const reason=motion.talkState;
    let summary='等待頭部動作就緒';
    if(!motion.allowed)summary='動作關閉，可先純對話';
    else if(reason.startsWith('隨播放微晃'))summary='隨說話自然微晃';
    else if(reason==='執行頭部指令')summary='執行語音動作';
    else if(reason==='手動頭部角度接管')summary='手動角度控制中';
    else if(reason==='微晃開關關閉')summary='自然微晃已關閉';
    else if(['等待播放','等待聲音／收回中'].includes(reason))summary='等待說話，結束後收回';
    else if(reason==='手動操作／中止後暫停')summary='動作已暫停';
    setText(el('voice-head-state'),`頭部：${summary}。`);
    if(!el('voice-head-details').open)return;
    setText(el('voice-head-reason'),reason);
    const degrees=value=>{
      if(!Number.isFinite(value))return '—';
      const angle=value*180/Math.PI;
      return (Math.abs(angle)<.05?0:angle).toFixed(1);
    };
    for(let i=0;i<4;i++){
      setText(el('voice-head-command-'+i),degrees(motion.headCommand[i]));
      setText(el('voice-head-feedback-'+i),degrees(lastStatus?.head?.[i]));
    }
  }
  el('voice-head-details').addEventListener('toggle',()=>{if(el('voice-head-details').open)renderHeadStatus(performance.now(),true);});
  setInterval(()=>{
    player?.pump();
    renderHeadStatus(performance.now());
    const d=motion.lastDrive;
    if(d)el('voice-move-state').textContent=`${d.preview?'預覽 · ':''}${d.steps===null?'':d.steps+'步換算 '}${d.duration/1000} 秒 · 已送 ${d.sent} 次／板上接受 ${d.accepted} 次／速度回讀 ${d.echoes} 次 · ${d.error||d.reason||'移動中'}${d.reason&&!d.echoes?'（尚未確認板上速度）':''}`;
    if(cameraMode){
      const {active:audible,level}=cameraTimeline.sample();
      const open=DuckVoiceCore.clamp((level-.012)/.14,0,1);
      motion.setSpeech(el('voice-lips').checked?open:0,el('voice-lips').checked&&audible);motion.setTalking(open,audible);
      if(ready)state(muted?'頭部收音已暫停':audible?'頭部喇叭正在播放':'頭部相機已連線 · 可說 Hey Jarvis 或按喚醒');return;
    }
    if(!ctx||!analyser){motion.setSpeech(0,false);motion.setTalking(0,false);return;}
    analyser.getFloatTimeDomainData(pcmProbe);let sum=0;for(const v of pcmProbe)sum+=v*v;
    const rms=Math.sqrt(sum/pcmProbe.length),open=DuckVoiceCore.clamp((rms-.012)/.14,0,1);
    const audible=ctx.state==='running'&&!!player?.active;
    motion.setSpeech(el('voice-lips').checked?open:0,el('voice-lips').checked&&audible);
    motion.setTalking(open,audible);
    if(ready&&player?.active)state('Duck 正在說話');
    else if(ready&&el('voice-state').textContent==='Duck 正在說話')state(muted?'收音暫停':'正在聆聽');
  },40);
  fetch('/voice/config').then(r=>r.json()).then(c=>{el('voice-note').textContent=c.configured?`語音服務已就緒 · ${c.model} · 按「開始對話」使用麥克風。`:'請先設定伺服器端語音服務；原有 Duck 控制仍可使用。';}).catch(()=>{});
  buttons();
})();
