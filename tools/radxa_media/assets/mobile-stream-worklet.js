// Preserve fractional resampling phase across render quanta (44.1/48 kHz).
class PhoneStreamPCM extends AudioWorkletProcessor {
  constructor() {
    super();
    this.weight=0; this.sum=0; this.index=0;
    this.frame=new Int16Array(720);
  }
  process(inputs) {
    const channel=inputs[0]?.[0];
    if(!channel)return true;
    for(const sample of channel) {
      let remaining=24000/sampleRate;
      while(remaining>1e-9) {
        const take=Math.min(1-this.weight,remaining);
        this.sum+=sample*take;this.weight+=take;remaining-=take;
        if(this.weight>=1-1e-9) {
          this.frame[this.index++]=Math.max(-32768,Math.min(32767,Math.round(this.sum*32767)));
          this.sum=0;this.weight=0;
          if(this.index===720) {
            this.port.postMessage(this.frame.buffer,[this.frame.buffer]);
            this.frame=new Int16Array(720);this.index=0;
          }
        }
      }
    }
    return true;
  }
}
registerProcessor('phone-stream-pcm',PhoneStreamPCM);
