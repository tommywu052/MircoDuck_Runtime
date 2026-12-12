
let switchingController=false, displayedController=null;
function renderController(){
  const mode=state?.navigation_controller||'legacy';
  $('navigation-controller').value=mode;
  $('navigation-controller').disabled=switchingController||!!state?.active||!state;
  $('controller-description').textContent=mode==='rl'
    ?'沿用目前地圖與 A* 路線；PC 執行 RL 避障，PC 中斷時暫停並保留目標。'+(state?.rl_problem?' 尚未就緒：'+state.rl_problem:'')
    :'使用原有地圖導航；切換控制方式不會重設位置或啟動馬達。';
  if(displayedController!==null&&displayedController!==mode){
    planRequest++;plan=null;
    $('route').textContent='控制方式已更換，請重新預覽所選目標。';
  }
  displayedController=mode;
  if(mode==='rl'){
    $('arrival-mode').value='none';$('yaw-field').hidden=true;
  }
}
$('navigation-controller').onchange=async()=>{
  const controller=$('navigation-controller').value;
  switchingController=true;planRequest++;plan=null;buttons();
  try{
    await post('navigation-controller',{controller},3000);
    await poll();
    message('已切換導航控制方式；位置與底圖保持不變，請重新預覽目標後再開始。');
  }catch(e){message(e.message,true);}
  finally{switchingController=false;buttons();}
};
