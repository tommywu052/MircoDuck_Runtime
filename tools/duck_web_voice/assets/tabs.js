/* In-page views retain the same websocket, heartbeat and control ownership. */
(()=>{
  const tabs=[document.getElementById('duck-control-tab'),document.getElementById('duck-voice-tab')];
  if(tabs.some(t=>!t))return;
  let selected=0;
  function select(index,initial=false){
    if(!initial&&selected!==index)window.DuckWeb?.zero();
    selected=index;
    tabs.forEach((tab,i)=>{
      const active=i===index;
      tab.setAttribute('aria-selected',String(active));tab.tabIndex=active?0:-1;
      document.getElementById(tab.getAttribute('aria-controls')).hidden=!active;
    });
    try{localStorage.setItem('duck-active-view',index?'voice':'control');}catch(_){}
  }
  tabs.forEach((tab,index)=>{
    tab.addEventListener('click',()=>select(index));
    tab.addEventListener('keydown',event=>{
      if(!['ArrowLeft','ArrowRight','Home','End'].includes(event.key))return;
      event.preventDefault();const next=event.key==='Home'?0:event.key==='End'?1:1-index;
      select(next);tabs[next].focus();
    });
  });
  document.querySelector('header nav a[href="/"]')?.addEventListener('click',event=>{event.preventDefault();select(0);});
  document.querySelectorAll('a[href="/#voice-panel"]').forEach(a=>a.addEventListener('click',event=>{event.preventDefault();select(1);tabs[1].focus();}));
  let initial=0;
  try{initial=localStorage.getItem('duck-active-view')==='voice'?1:0;}catch(_){}
  if(['#voice-panel','#camera-voice-panel'].includes(location.hash))initial=1;
  select(initial,true);
})();
