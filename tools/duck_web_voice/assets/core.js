/* Mouth mapping and 90 ms singing slew adapted from pollen-robotics/microduck,
 * Apache-2.0, commit 942e58e3aa6dbb28e7037203fff11866122c7567.
 * Duck calibrated range is 0..30 degrees (Pollen alpha is -5..30).
 */
(function(root){
  'use strict';
  const clamp=(n,a,b)=>Number.isFinite(n)?Math.max(a,Math.min(b,n)):a;
  const mouthTarget=(open)=>30*clamp(open,0,1);
  class CameraPlaybackTimeline {
    constructor(clock=()=>performance.now()){this.clock=clock;this.clear();}
    clear(){this.queue=[];}
    append(data){
      const now=this.clock(),duration=Number(data.duration_s)*1000;
      this.sample(now);
      if(!Number.isFinite(duration)||duration<=0||duration>1000||!Array.isArray(data.levels)||this.queue.length>=32)return;
      const start=Math.max(now+clamp(data.delay_ms||0,0,1000),this.queue.at(-1)?.end||now);
      this.queue.push({start,end:start+duration,interval:data.interval_ms||40,levels:data.levels});
    }
    sample(now=this.clock()){
      while(this.queue.length&&this.queue[0].end<=now)this.queue.shift();
      const part=this.queue[0],active=!!part&&now>=part.start;
      return {active,level:active?(part.levels[Math.min(part.levels.length-1,Math.floor((now-part.start)/part.interval))]||0):0};
    }
  }
  const cartoonProfile=level=>[
    {rate:1.22,high:180,nasal:1600,gain:7,drive:2,depth:0},
    {rate:1.4,high:260,nasal:1800,gain:11,drive:3.5,depth:.18},
    {rate:1.55,high:320,nasal:1900,gain:14,drive:5,depth:.3}
  ][Math.round(clamp(level,1,3))-1];
  // Receiving faster than playback is normal. Retain bounded PCM, but create
  // Web Audio sources only for the next 600 ms, in at most 200 ms slices.
  class PlaybackQueue {
    constructor(context,output,{maxSeconds=120,aheadSeconds=.6}={}){
      this.context=context;this.output=output;this.maxSeconds=maxSeconds;this.aheadSeconds=aheadSeconds;
      this.pending=[];this.pendingSeconds=0;this.sources=new Set();this.timeline=[];this.items=new Map();this.nextAt=0;
    }
    get active(){return this.pending.length>0||this.sources.size>0;}
    get bufferedSeconds(){return this.pendingSeconds+Math.max(0,this.nextAt-this.context.currentTime);}
    enqueue(buffer,item,contentIndex=0,{rate=1,output=this.output}={}){
      const duration=buffer.duration,key=item+':'+contentIndex;
      if(!Number.isFinite(rate)||rate<.5||rate>2||!Number.isFinite(duration)||duration<=0||this.bufferedSeconds+duration/rate>this.maxSeconds||this.pending.length>=4096||(!this.items.has(key)&&this.items.size>=128))return false;
      let record=this.items.get(key);
      if(!record){record={item,contentIndex,total:0,played:0};this.items.set(key,record);}
      this.pending.push({buffer,record,itemOffset:record.total,audioOffset:0,rate,output});
      record.total+=duration;this.pendingSeconds+=duration/rate;this.pump();return true;
    }
    pump(){
      const ctx=this.context,now=ctx.currentTime,audible=Math.max(0,now-(ctx.outputLatency||0));
      this.timeline=this.timeline.filter(s=>{
        if(s.end>audible)return true;
        s.record.played=Math.max(s.record.played,s.offset+s.duration);return false;
      });
      if(ctx.state==='suspended'||ctx.state==='closed')return;
      while(this.pending.length&&this.nextAt-now<this.aheadSeconds){
        const q=this.pending[0],duration=Math.min(.2*q.rate,q.buffer.duration-q.audioOffset);
        const source=ctx.createBufferSource();source.buffer=q.buffer;source.playbackRate.value=q.rate;source.connect(q.output);
        const start=Math.max(now+.025,this.nextAt);
        this.timeline.push({record:q.record,offset:q.itemOffset+q.audioOffset,start,end:start+duration/q.rate,duration,rate:q.rate});
        this.sources.add(source);source.onended=()=>{this.sources.delete(source);source.disconnect();};
        source.start(start,q.audioOffset,duration);this.nextAt=start+duration/q.rate;
        q.audioOffset+=duration;this.pendingSeconds=Math.max(0,this.pendingSeconds-duration/q.rate);
        if(q.buffer.duration-q.audioOffset<1e-7)this.pending.shift();
      }
    }
    stop(){
      const audible=Math.max(0,this.context.currentTime-(this.context.outputLatency||0));
      for(const s of this.timeline)if(audible>s.start)s.record.played=Math.max(s.record.played,s.offset+clamp((audible-s.start)*s.rate,0,s.duration));
      const truncations=[];
      for(const r of this.items.values())if(r.total-r.played>.001)truncations.push({
        type:'truncate',item_id:r.item,content_index:r.contentIndex,audio_end_ms:Math.floor(r.played*1000)});
      for(const source of this.sources){try{source.stop();}catch(_){}source.disconnect();}
      this.sources.clear();this.pending=[];this.pendingSeconds=0;this.timeline=[];this.items.clear();this.nextAt=this.context.currentTime;
      return truncations;
    }
  }
  // Decisions follow received speech duration, so packet burst size does not
  // create overlapping sounds. PlaybackQueue preserves their actual order.
  class SpeechStyle {
    constructor(random=Math.random){this.random=random;this.reset();}
    reset(){this.items=new Map();}
    step(item,duration,mode,interjections){
      let r=this.items.get(item);
      if(!r){r={seconds:0,next:mode==='duck'?0:2+this.random()*3,count:0};this.items.set(item,r);}
      r.seconds+=duration;
      const limit=mode==='duck'?10:3;
      if((mode==='duck'||interjections)&&r.seconds>=r.next&&r.count<limit){
        r.count++;r.next=r.seconds+(mode==='duck'?1.2+this.random():4+this.random()*4);
        return ['chirp','greet','coo','inquire'][Math.min(3,Math.floor(this.random()*4))];
      }
      return null;
    }
  }
  class VoiceMotion {
    constructor(clock=()=>performance.now(),random=Math.random) {
      this.clock=clock;this.random=random;this.allowed=false;this.status=null;this.statusAt=-Infinity;
      this.epoch=null;this.gesture=null;this.drive=null;this.mouth=null;this.speech=0;
      this.moveScale='standard';this.stepSeconds=.5;this.driveReports=[];this.lastDrive=null;
      this.speechAt=-Infinity;this.speechOwns=false;this.filteredMouth=0;this.lastTick=clock();
      this.talkingHeadEnabled=true;this.talkActive=false;this.talkBlocked=false;this.talkAt=-Infinity;
      this.talkLevel=0;this.talkHead=[0,0,0,0];this.talkSegment=null;
      this.lastVoicedAt=-Infinity;this.talkState='等待播放';this.headCommand=[0,0,0,0];
      this.talkPattern=-1;
    }
    updateStatus(s) {
      const epoch=s.web_loss?.control_epoch??0;
      if(this.epoch!==null&&epoch!==this.epoch)this.cancel('控制權版本改變');
      if(this.status&&this.status.mode!==s.mode)this.cancel('控制模式改變');
      if(this.status&&['off','calibrate','servo_debug'].includes(s.mode))this.cancel('控制器已卸力');
      if(s.web_control?.owner&&s.web_control.owner!==this.clientId)this.cancel('另一個頁面正在控制');
      this.epoch=epoch;this.status=s;this.statusAt=this.clock();
      const d=this.drive;
      if(d&&d.sent>0&&s.command?.some((v,i)=>Math.abs(v)>1e-4&&Math.sign(v)===Math.sign(d.twist[i])))d.echoes++;
    }
    setAllowed(value){this.allowed=!!value;if(!value)this.cancel();}
    ready(head=false){
      const s=this.status;
      if(!this.allowed)throw Error('請先開啟「語音控制 Duck」。');
      if(!s||this.clock()-this.statusAt>1000)throw Error('Duck 狀態已過期，等待新的回報。');
      if(s.web_control?.owner&&s.web_control.owner!==this.clientId)throw Error('另一個頁面正在控制 Duck；請先卸力並接管此頁。');
      if(s.web_loss?.active||!s.control_ready)throw Error('Duck 尚未就緒或正在斷線保護。');
      if(!['policy','hold','shadow'].includes(s.mode))throw Error('請先在原控制面板選擇行走或不上力預覽。');
      if(s.mode!=='shadow'&&!s.enabled)throw Error('等待舵機上力回報。');
      if(head&&s.mode==='hold')throw Error('目前是固定站姿，請切回行走或預覽後再移動／轉頭。');
      if(s.pick?.active||s.roulade?.active||(s.recovery?.active&&s.recovery.phase!=='walk')||(head&&s.sitstand?.active))
        throw Error('目前技能接管頭部／嘴巴，請等動作完成。');
      return s;
    }
    schedule(args){
      const a=args.action, head=['look','nod','shake','tilt','move'].includes(a);
      const s=this.ready(head);
      if(a==='move'){
        const directions={forward:[1,0,0],backward:[-1,0,0],left:[0,1,0],right:[0,-1,0],turn_left:[0,0,1],turn_right:[0,0,-1]};
        const vector=directions[args.direction];if(!vector)throw Error('請指定前進、後退、左移、右移、左轉或右轉。');
        if(args.count!==undefined)throw Error('移動請使用 steps 步數。');
        if(args.steps!==undefined&&(!Number.isInteger(args.steps)||args.steps<1||args.steps>20||args.duration_s!==undefined))throw Error('步數須為1至20的整數，不能同時指定秒數。');
        if(args.duration_s!==undefined&&(!Number.isFinite(args.duration_s)||args.duration_s<.2||args.duration_s>20))throw Error('秒數須介於0.2至20秒。');
        const steps=args.duration_s===undefined?(args.steps??1):null;
        const secondsPerStep=clamp(this.stepSeconds,.2,1);
        const duration=(steps===null?args.duration_s:steps*secondsPerStep)*1000,amount=clamp(args.amount??.6,0,1);
        this.stopDrive('新移動指令取代');
        // User-observed walking threshold: both vx and vy need 0.2. Do not
        // silently reduce that below the threshold using the model's amount.
        const limits=this.moveScale==='gentle'?[.12,.08,.35]:[.25,.2,.65];
        const scale=this.moveScale==='gentle'?amount:(amount>0?1:0);
        this.drive={twist:vector.map((v,i)=>v*limits[i]*scale),start:this.clock(),duration,
          direction:args.direction,steps,secondsPerStep,unit:steps===null?'seconds':'estimated_steps',sent:0,accepted:0,echoes:0,error:'',reason:'',preview:s.mode==='shadow',at:new Date().toISOString()};
        this.lastDrive=this.drive;this.driveReports.push(this.drive);if(this.driveReports.length>30)this.driveReports.shift();
        return {ok:true,state:'scheduled',preview:s.mode==='shadow',duration_s:duration/1000,twist:this.drive.twist,
          steps,unit:this.drive.unit,seconds_per_step:steps===null?null:secondsPerStep,
          message:steps===null?'依指定秒數執行，結束歸零；尚未確認實際位移。':`依估算節奏執行${steps}步，沒有落腳計數回報；不可說已精確走完。`};
      }
      const duration=clamp(args.duration_s??(head?2+this.random()*.8:2),.2,5)*1000;
      const amount=clamp(args.amount??(head ? .85 : .6),0,1);
      if(head){
        const variation=.85+this.random()*.15;
        const count=Math.round(clamp(args.count??(this.random()<.5?1:2),1,3));
        let axis=2,sign=1;
        if(a==='look'){
          const direction=args.direction??'center';
          axis=['up','down'].includes(direction)?1:2;
          sign=['right','down'].includes(direction)?-1:1;
          this.gesture={kind:a,axis,amplitude:direction==='center'?0:sign*(axis===2?.55:.38)*amount*variation,start:this.clock(),duration};
        }else if(a==='tilt'){
          const direction=args.direction??'both';
          if(!['left','right','both','center'].includes(direction))throw Error('側傾方向須為左、右或左右。');
          this.gesture={kind:direction==='both'?'tilt':'look',axis:3,
            amplitude:(direction==='center'?0:direction==='left'?-1:1)*.4*amount*variation,
            count,start:this.clock(),duration};
        }else this.gesture={kind:a,axis:a==='nod'?1:2,amplitude:(a==='nod'?.38:.55)*amount*variation,
          count,start:this.clock(),duration};
      }else if(a==='mouth')this.mouth={value:amount,until:this.clock()+duration};
      else throw Error('Unsupported expressive action');
      return {ok:true,state:'scheduled',preview:s.mode==='shadow',duration_s:duration/1000,
        message:'由現有心跳送出；尚未確認機械動作完成。'};
    }
    setSpeech(open,active){
      this.speech=clamp(open,0,1);this.speechAt=this.clock();
      if(active)this.speechOwns=true;
    }
    setTalking(open,active){
      this.talkLevel=clamp(open,0,1);this.talkActive=!!active;this.talkAt=this.clock();
      if(active&&this.talkLevel>.01)this.lastVoicedAt=this.talkAt;
      if(!active)this.talkBlocked=false;
    }
    resetTalking(){this.talkHead=[0,0,0,0];this.talkSegment=null;}
    talkingHead(now,dt){
      // Speech contains short pauses between syllables. Keep the trajectory
      // through those pauses instead of restarting its slow ease-in every time.
      const active=this.talkActive&&now-this.lastVoicedAt<450&&now-this.talkAt<250&&!this.talkBlocked;
      this.talkState=this.talkBlocked?'手動操作／中止後暫停':active?'隨播放微晃':'等待聲音／收回中';
      if(active&&!this.talkSegment){
        // Alternate dominant axes instead of drifting every axis in the same way.
        const selected=Math.min(3,Math.floor(this.random()*4));
        this.talkPattern=selected===this.talkPattern?(selected+1)%4:selected;
        const weights=[[.3,.25,1,.25],[.3,.35,.3,1],[.6,1,.2,.2],[.8,.7,.8,.8]][this.talkPattern];
        const limits=[.08,.23,.36,.28];
        this.talkSegment={start:now,duration:1000+this.random()*800,from:[...this.talkHead],pattern:this.talkPattern,
          to:limits.map((limit,i)=>{
            const r=this.random()*2-1;
            const sign=Math.abs(this.talkHead[i])>limit*.25?-Math.sign(this.talkHead[i]):Math.sign(r||1);
            return sign*(.65+.35*Math.abs(r))*limit*weights[i];
          })};
      }
      let target=[0,0,0,0];
      if(active){
        const s=this.talkSegment,u=clamp((now-s.start)/s.duration,0,1),ease=u*u*(3-2*u);
        this.talkState='隨播放微晃 · '+['左右看','側傾','點頭','綜合擺動'][s.pattern];
        target=s.from.map((v,i)=>v+(s.to[i]-v)*ease);
        if(s.pattern===2){
          // A single nod arc returns toward neutral before the next expression.
          target[0]=s.from[0]*(1-ease)+s.to[0]*Math.sin(Math.PI*u);
          target[1]=s.from[1]*(1-ease)+s.to[1]*Math.sin(Math.PI*u);
        }
        if(u>=1)this.talkSegment=null;
      }else this.talkSegment=null;
      const alpha=1-Math.exp(-dt/.22);
      this.talkHead=this.talkHead.map((v,i)=>{
        const step=clamp((target[i]-v)*alpha,-.55*dt,.55*dt),x=v+step;
        return Math.abs(x)<.0001?0:x;
      });
      return this.talkHead;
    }
    stopDrive(reason){if(this.drive){this.drive.reason=reason;this.drive.elapsed_ms=this.clock()-this.drive.start;this.drive=null;}}
    commandResult(report,result,error){
      if(!report)return;
      if(error||result?.accepted===false||result?.movement_blocked){
        report.error=error||result.reason||'控制器阻擋移動';
        if(this.drive===report)this.stopDrive(report.error);
      }else if(result?.accepted===true)report.accepted++;
    }
    cancel(reason='已取消'){this.gesture=null;this.stopDrive(reason);this.mouth=null;this.speech=0;this.speechAt=-Infinity;this.speechOwns=false;this.filteredMouth=0;this.resetTalking();this.lastVoicedAt=-Infinity;this.talkBlocked=true;this.talkState=reason;}
    merge(command){
      const now=this.clock(),dt=clamp((now-this.lastTick)/1000,0,.1);this.lastTick=now;
      const result={...command,head:[...command.head],twist:[...command.twist]};
      this.headCommand=[...command.head];
      try{this.ready();}catch(e){this.cancel(e.message);return result;}
      if(this.drive){
        try{this.ready(true);}catch(e){this.stopDrive(e.message);}
        if(command.twist.some(v=>v!==0))this.stopDrive('手動移動接管');
        const d=this.drive;
        if(d){
          const elapsed=now-d.start;
          if(elapsed>=d.duration)this.stopDrive('時間到，已歸零');
          else result.twist=d.twist.map(v=>v*clamp(Math.min(elapsed,d.duration-elapsed)/100,0,1));
          if(result.twist.some(v=>v!==0))d.sent++;
        }
      }
      let headReady=true,headReason='';
      try{this.ready(true);}catch(e){headReady=false;headReason=e.message;}
      const manualHead=command.head.some(v=>Math.abs(v)>1e-4);
      if(manualHead){this.gesture=null;this.talkBlocked=true;}
      const explicitHead=!!this.gesture;
      if(this.gesture){
        try{this.ready(true);}catch(_){this.gesture=null;}
        const g=this.gesture;
        if(g){
          const u=(now-g.start)/g.duration;
          if(u>=1)this.gesture=null;
          else{
            const edge=clamp(Math.min(u,1-u)*6,0,1),fade=edge*edge*(3-2*edge);
            const value=g.kind==='look'?g.amplitude*fade:g.amplitude*Math.sin(u*Math.PI*2*g.count)*Math.sin(Math.PI*u);
            result.head=[0,0,0,0];result.head[g.axis]=value;
          }
        }
      }
      if(headReady&&!manualHead&&!explicitHead&&this.talkingHeadEnabled){
        const offset=this.talkingHead(now,dt);
        result.head=result.head.map((v,i)=>v+offset[i]);
      }else{
        this.resetTalking();
        this.talkState=!headReady?headReason:manualHead?'手動頭部角度接管':explicitHead?'執行頭部指令': '微晃開關關閉';
      }
      this.headCommand=[...result.head];
      if(this.mouth&&now>=this.mouth.until)this.mouth=null;
      const speechFresh=now-this.speechAt<250;
      if(this.mouth||this.speechOwns){
        const target=this.mouth?this.mouth.value:(speechFresh?this.speech:0);
        // Exact upstream chorale slew: alpha = clamp(period / 0.09, 0, 1).
        this.filteredMouth+=(target-this.filteredMouth)*clamp(dt/.09,0,1);
        result.mouth=mouthTarget(this.filteredMouth);
        if(!this.mouth&&target===0&&this.filteredMouth<.002){
          result.mouth=0;this.filteredMouth=0;this.speechOwns=false;
        }
      }
      return result;
    }
  }
  root.DuckVoiceCore={VoiceMotion,PlaybackQueue,CameraPlaybackTimeline,SpeechStyle,cartoonProfile,mouthTarget,clamp};
  if(typeof module!=='undefined')module.exports=root.DuckVoiceCore;
})(typeof globalThis!=='undefined'?globalThis:this);
