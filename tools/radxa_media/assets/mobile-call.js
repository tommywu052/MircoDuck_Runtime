/* Browser capture remains active during playback. Duck receives the same PCM.
 * Browser AEC is requested, but external-speaker echo must be measured on site.
 */
class DuckCall {
  constructor({note=()=>{},ended=()=>{},mirror=true}={}) {
    this.note=note;this.ended=ended;this.mirror=mirror;
    this.closed=false;this.ready=false;this.epoch=0;this.blocked=false;
    this.sources=new Set();this.nextPlay=0;this.drain=null;
    this.metrics={sentFrames:0,receivedFrames:0,interruptions:0,staleFrames:0};
  }
  check() {if(this.closed||document.hidden)throw Error('通話已取消');}
  async start() {
    try {
      // Unlock audio in the original user gesture, before requesting permission.
      this.context=new AudioContext({latencyHint:'interactive'});
      await this.context.resume();this.check();
      const stream=await navigator.mediaDevices.getUserMedia({audio:{channelCount:1,
        echoCancellation:{exact:true},noiseSuppression:true,autoGainControl:true},video:false});
      if(this.closed){stream.getTracks().forEach(t=>t.stop());throw Error('通話已取消');}
      this.stream=stream;this.check();
      const settings=stream.getAudioTracks()[0].getSettings();
      this.metrics.captureSettings=settings;
      if(settings.echoCancellation===false)throw Error('瀏覽器未啟用回音消除');
      for(const track of stream.getTracks())track.onended=()=>this.stop('麥克風已中斷');
      await this.context.audioWorklet.addModule('/assets/mobile-stream-worklet.js');this.check();
      this.input=this.context.createMediaStreamSource(stream);
      this.node=new AudioWorkletNode(this.context,'phone-stream-pcm');
      this.silent=this.context.createGain();this.silent.gain.value=0;
      this.input.connect(this.node);this.node.connect(this.silent).connect(this.context.destination);
      this.node.port.onmessage=e=>{
        if(!this.ready||this.closed)return;
        if(this.socket.bufferedAmount>96000){this.stop('網路上傳壅塞，通話已停止');return;}
        this.socket.send(e.data);this.metrics.sentFrames++;
      };
      this.context.onstatechange=()=>{
        if(this.ready&&this.context.state!=='running')this.stop('音訊暫停，通話已結束');
      };
      await new Promise((resolve,reject)=>{
        this.resolveReady=resolve;this.rejectReady=reject;
        this.socket=new WebSocket(`${location.protocol==='https:'?'wss:':'ws:'}//${location.host}/voice-stream?mirror=${this.mirror?1:0}`);
        this.timer=setTimeout(()=>this.stop('語音連線逾時'),15000);
        this.socket.onmessage=e=>{try{this.handle(JSON.parse(e.data));}catch{this.stop('語音資料格式錯誤');}};
        this.socket.onclose=event=>{
          console.warn('Duck call closed',{code:event.code,clean:event.wasClean,...this.metrics});
          this.stop('通話連線已中斷');
        };
        this.socket.onerror=()=>this.stop('無法建立語音連線');
      });
      this.check();
    } catch(error) {
      await this.stop(error.name==='NotAllowedError'?'請允許麥克風權限':error.message);
      throw error;
    }
  }
  handle(data) {
    if(this.closed)return;
    if(data.type==='error'){this.stop(data.message||'語音服務中斷');return;}
    if(!Number.isInteger(data.epoch)||data.epoch<0)throw Error('Invalid epoch');
    if(data.epoch<this.epoch){this.metrics.staleFrames++;return;}
    if(data.type==='ready') {
      if(data.protocol!==2||data.sample_rate!==24000||data.speaker!=='browser'||data.mirror!==this.mirror)throw Error('Invalid audio setup');
      clearTimeout(this.timer);this.ready=true;this.resolveReady();this.resolveReady=this.rejectReady=null;
      this.note(this.mirror?'持續聆聽 · 手機與 Duck 播放 · 可直接插話':'持續聆聽 · 手機播放 · 可直接插話');return;
    }
    if(data.type==='interrupt') {
      this.epoch=data.epoch;this.blocked=false;this.stopPlayback();this.metrics.interruptions++;
      this.note('正在聆聽…');return;
    }
    if(data.epoch!==this.epoch||this.blocked)return;
    if(data.type==='audio') {
      const bytes=Uint8Array.from(atob(data.pcm),c=>c.charCodeAt(0));
      if(!bytes.length||bytes.length>7680||bytes.length%2)throw Error('Invalid PCM');
      const pcm=new DataView(bytes.buffer),samples=new Float32Array(bytes.length/2);
      for(let i=0;i<samples.length;i++)samples[i]=pcm.getInt16(i*2,true)/32768;
      const buffer=this.context.createBuffer(1,samples.length,24000);buffer.copyToChannel(samples,0);
      const source=this.context.createBufferSource();source.buffer=buffer;source.connect(this.context.destination);
      this.nextPlay=Math.max(this.nextPlay,this.context.currentTime+.06);
      if(this.nextPlay-this.context.currentTime>3)throw Error('Playback queue overflow');
      this.sources.add(source);
      source.onended=()=>{source.disconnect();this.sources.delete(source);this.ackDrain();};
      source.start(this.nextPlay);this.nextPlay+=buffer.duration;this.metrics.receivedFrames++;
      this.note('小鴨正在回答 · 可以直接插話');
    } else if(data.type==='audio_end') {
      if(!Number.isInteger(data.drain_id))throw Error('Invalid drain');
      this.drain={epoch:data.epoch,drain_id:data.drain_id};this.ackDrain();
    } else if(data.type==='turn_failed')this.note(data.message);
    else if(data.type==='thinking')this.note('小鴨正在想 · 可以繼續說話');
    else if(data.type==='listening')this.note('持續聆聽 · 直接說話即可');
    else if(data.type==='transcript'&&data.role==='assistant')this.note(data.text);
  }
  ackDrain() {
    if(this.drain&&!this.sources.size&&!this.closed&&!this.blocked) {
      this.send({type:'played',...this.drain});this.drain=null;
    }
  }
  send(data) {if(this.socket?.readyState===WebSocket.OPEN)this.socket.send(JSON.stringify(data));}
  stopPlayback() {
    this.drain=null;
    for(const source of this.sources){source.onended=null;try{source.stop();}catch{}source.disconnect();}
    this.sources.clear();this.nextPlay=0;
  }
  interrupt() {
    if(!this.ready||this.closed)return;
    this.blocked=true;this.stopPlayback();this.send({type:'cancel'});
    this.note('已打斷回答，繼續聆聽');
  }
  async stop(message='通話已結束') {
    if(this.closed)return;
    this.closed=true;this.ready=false;clearTimeout(this.timer);this.stopPlayback();
    this.rejectReady?.(Error(message));this.resolveReady=this.rejectReady=null;
    if(this.socket){
      this.socket.onclose=this.socket.onerror=this.socket.onmessage=null;
      const reasons={'通話已結束':'user_end','通話已取消':'cancelled','麥克風已中斷':'microphone_ended',
        '網路上傳壅塞，通話已停止':'upload_congested','音訊暫停，通話已結束':'audio_suspended',
        '語音連線逾時':'connect_timeout','語音資料格式錯誤':'audio_data_error',
        '通話連線已中斷':'transport_closed','無法建立語音連線':'connect_error'};
      this.socket.close(1000,'browser:'+(reasons[message]||'server_error'));
    }
    this.stream?.getTracks().forEach(t=>{t.onended=null;t.stop();});
    this.input?.disconnect();this.node?.disconnect();this.silent?.disconnect();
    if(this.node)this.node.port.onmessage=null;
    if(this.context){this.context.onstatechange=null;await this.context.close().catch(()=>{});}
    this.note(message);this.ended();
  }
}
window.DuckCall=DuckCall;
