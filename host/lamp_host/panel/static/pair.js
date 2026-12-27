const $=id=>document.getElementById(id);
let data,loading=false,pending;
function warn(){
  const current=data?.interfaces.find(i=>i.ip===$('ip').value);
  $('warn').textContent=!current?'没有可用的局域网地址，请先连接手机热点。':
    data.ip && data.ip!==current.ip?'网卡已变化，请重新开启遥控。':
    !current.matches && !data.online?'所选网卡与台灯 '+data.device+' 不在同一网段。主控离线时仅能演示语音。':'';
  $('on').disabled=!current;
}
async function refresh(body){
  if(loading){if(body)pending=body;return;}
  loading=true;
  try{
    const r=await fetch('/api/show',{method:body?'POST':'GET',cache:'no-store',
      headers:{'X-Panel-Token':$('key').content,'Content-Type':'application/json'},
      body:body?JSON.stringify(body):undefined});
    if(r.status===403){location.reload();return;}
    const d=await r.json();
    if(!r.ok)throw Error(d.detail||'连接失败');
    if(!data||JSON.stringify(d.interfaces)!==JSON.stringify(data.interfaces)){
      $('ip').replaceChildren(...d.interfaces.map(i=>new Option(i.name+' · '+i.ip,i.ip)));
      if(d.ip&&d.interfaces.some(i=>i.ip===d.ip))$('ip').value=d.ip;
    }
    if(d.closed){
      clearInterval(timer);
      pending=null;
      document.querySelector("main").textContent="正在关闭全部服务，可以关闭此页面。";
      return;
    }
    $('quit').hidden=!d.unified;
    data=d;warn();
    $('online').textContent=d.online?'● 主控在线':'○ 主控离线';
    $('peer').textContent=d.paired?'已连接遥控器':d.address?'等待手机扫码':'尚未开启';
    $('pair').hidden=$('off').hidden=!d.address;
    $('empty').hidden=!!d.address;
    $('on').textContent=d.address?'重新开启并换码':'开启手机遥控';
    if(d.address){
      if($('qr').src!==d.code)$('qr').src=d.code;
      $('address').textContent=d.address;
      $('address').href=d.address+'#'+d.pin;
      $('pin').textContent=d.pin;
    }
    if(body)$('err').textContent='';
  }catch(e){$('err').textContent=e.message;}
  finally{loading=false;if(pending){const next=pending;pending=null;refresh(next);}}
}
$('ip').onchange=warn;
$('on').onclick=()=>refresh({ip:$('ip').value});
$('off').onclick=()=>refresh({stop:true});
$('quit').onclick=()=>{if(confirm('停止本次启动的全部服务和机械臂？'))refresh({quit:true});};
refresh();const timer=setInterval(()=>{if(!document.hidden)refresh()},2500);
