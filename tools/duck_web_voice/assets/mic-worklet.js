/* Streaming low-pass box resampler: fractional boundaries persist across blocks. */
class DuckMic extends AudioWorkletProcessor {
  constructor(){super();this.ratio=sampleRate/24000;this.remaining=this.ratio;this.sum=0;this.used=0;this.frame=[];}
  process(inputs,outputs){
    for(const output of outputs)for(const channel of output)channel.fill(0);
    const input=inputs[0]?.[0];if(!input)return true;
    for(const sample of input){
      let left=1;
      while(left>1e-9){
        const n=Math.min(left,this.remaining);this.sum+=sample*n;this.used+=n;this.remaining-=n;left-=n;
        if(this.remaining<1e-9){
          const v=Math.max(-1,Math.min(1,this.sum/this.used));this.frame.push(Math.round(v*(v<0?32768:32767)));
          this.remaining=this.ratio;this.sum=0;this.used=0;
          if(this.frame.length===960){const data=new Int16Array(this.frame);this.port.postMessage(data.buffer,[data.buffer]);this.frame=[];}
        }
      }
    }
    return true;
  }
}
registerProcessor('duck-mic',DuckMic);
