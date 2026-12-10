#pragma once

const char viveCollectionPage[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Vive point sampling</title>
<style>
body{max-width:680px;margin:5vh auto;padding:0 18px;font:17px/1.55 system-ui,sans-serif;color:#173333}
fieldset{border:1px solid #bbcdca;border-radius:8px;margin:16px 0;padding:16px}
button,select{font:inherit;padding:8px;margin:4px}output{font:600 23px monospace}
button{cursor:pointer}progress{width:100%;accent-color:#14685e}#status{min-height:1.5em}
</style><main><h1>Vive point sampling</h1>
<p>Keep the robot stationary while sampling. The driving page can stay open in another tab. Points 1–6 follow the field photo. Point 7 is directly below the base station.</p>
<fieldset><legend>Live position (GPIO10)</legend><output id="xy">Connecting…</output></fieldset>
<p id="link" role="status">Connecting to the robot…</p>
<label>Recording session <select id="session"></select></label>
<button id="newSession" type="button">New session</button>
<label>Field position <select id="point"></select></label>
<button id="start" disabled>Record for 30 seconds</button>
<progress id="bar" max="30" value="0"></progress><p id="status">Waiting for data</p>
<h2>Completed runs</h2><ol id="runs"></ol>
<button id="pairCsv" disabled>Download points 5 and 6 (CSV)</button>
<button id="csv" disabled>Download all runs (CSV)</button>
<p>Keep this tab open and the screen awake while recording. This browser saves each completed run. You can repeat a point.</p>
<a href="/">Back to driving</a></main>
<script>
const el=id=>document.getElementById(id);
const prefix='team2-vive-v2/';
const sessions=new Map();
function readRun(key,value){
  if(!key?.startsWith(prefix)||!value)return;
  const id=key.slice(prefix.length).split('/')[0];
  try{
    const r=JSON.parse(value);
    if(Array.isArray(r.rows)){
      if(!sessions.has(id))sessions.set(id,new Map());
      sessions.get(id).set(key,r);
    }
  }catch{}
}
try{for(const k of Object.keys(localStorage))readRun(k,localStorage.getItem(k));}catch{}
let sessionId;
try{sessionId=sessionStorage.getItem(prefix+'current');}catch{}
let runs=[];
let active=null, lastFrame=-Infinity;
for(let p=1;p<=7;p++)el('point').add(new Option(p===7?'Point 7 · Below base station':'Point '+p,String(p)));
el('point').value='5';
function selectSession(id){
  sessionId=id;
  if(!sessions.has(id))sessions.set(id,new Map());
  try{sessionStorage.setItem(prefix+'current',id);}catch{}
  el('session').replaceChildren();
  for(const item of [...sessions.keys()].sort().reverse()){
    el('session').add(new Option(item.replace('T',' ').replace('Z',' UTC'),item));
  }
  el('session').value=id;
  runs=[...sessions.get(id).values()].sort((a,b)=>a.started.localeCompare(b.started));
  const lastPoint=runs.length?runs[runs.length-1].point:0;
  el('point').value=String(!lastPoint?5:lastPoint===6?6:Math.min(7,lastPoint+1));
  showRuns();
}
el('session').onchange=()=>{if(!active)selectSession(el('session').value);};
el('newSession').onclick=()=>{if(!active){selectSession(new Date().toISOString());el('bar').value=0;el('status').textContent='New session. Ready at point 5.';}};
window.addEventListener('storage',e=>{
  if(!e.key?.startsWith(prefix)||!e.newValue)return;
  readRun(e.key,e.newValue);
  if(!active)selectSession(sessionId);
});
function showRuns(){
  el('runs').replaceChildren();
  for(const r of runs){
    const li=document.createElement('li');
    const paired=r.rows.filter(row=>row[3]==='xy').length;
    li.textContent='Point '+r.point+' · Run '+r.take+' · Both axes locked in '+paired+' of '+r.rows.length+' frames';
    el('runs').append(li);
  }
  el('csv').disabled=!runs.length;
  el('pairCsv').disabled=![5,6].every(point=>runs.some(r=>r.point===point && r.rows.length));
}
function finish(){
  const r=active;
  const record={point:r.point,take:r.take,started:r.started,rows:r.rows};
  const key=prefix+sessionId+'/'+r.started+'-'+Math.random().toString(36).slice(2,8);
  sessions.get(sessionId).set(key,record);
  active=null;
  selectSession(sessionId);
  el('bar').value=30;
  el('point').value=String(r.point===6 ? 6 : Math.min(7,r.point+1));
  try{
    localStorage.setItem(key,JSON.stringify(record));
    el('status').textContent='Point '+r.point+' saved. Move the robot before starting the next run.';
  }catch{el('status').textContent='Browser storage unavailable. Download the CSV before leaving.';}
}
function tick(){
  const now=performance.now();
  if(active && now-active.t0>=30000)finish();
  const live=now-lastFrame<1200;
  if(!live)el('xy').textContent='Waiting for data…';
  el('point').disabled=!!active;
  el('newSession').disabled=el('session').disabled=!!active;
  el('start').disabled=!!active||!live;
  if(active){
    const sec=(now-active.t0)/1000;
    el('bar').value=sec;
    el('status').textContent='Point '+active.point+' · '+Math.ceil(30-sec)+' s left · '+active.rows.length+' frames received';
  }
}
el('start').onclick=()=>{
  if(active||performance.now()-lastFrame>=1200)return;
  const point=Number(el('point').value);
  active={point,take:1+runs.filter(r=>r.point===point).length,t0:performance.now(),started:new Date().toISOString(),rows:[]};
  tick();
};
const stream=new EventSource('/vive-events');
let reconnects=0, seenStream=false;
stream.onopen=()=>{
  if(seenStream)++reconnects;
  seenStream=true;
  el('link').textContent='Live connection open · Reconnects: '+reconnects;
};
stream.addEventListener('busy',()=>{el('link').textContent='All four live connections are in use. Retrying…';});
stream.addEventListener('vive',event=>{
  const [x,y]=JSON.parse(event.data);
  const now=performance.now();
  lastFrame=now;
  const lock=x&&y?'xy':x?'x_only':y?'y_only':'no_lock';
  el('xy').textContent='X '+(x||'—')+' / Y '+(y||'—')+' µs';
  if(active && now-active.t0<30000)active.rows.push([Math.floor(now-active.t0),x||'',y||'',lock]);
  else if(!active && !runs.length)el('status').textContent='Connected. Start recording when the robot is stationary.';
  tick();
});
stream.onerror=()=>{lastFrame=-Infinity;el('link').textContent='Live connection interrupted. Retrying…';tick();};
function downloadRuns(selected,filename){
  const lines=['point,take,start_utc,elapsed_ms,x_us,y_us,lock'];
  for(const r of selected){
    const prefix=[r.point,r.take,r.started];
    lines.push([...prefix,0,'','','start'].join(','));
    for(const row of r.rows)lines.push([...prefix,...row].join(','));
    lines.push([...prefix,30000,'','','end'].join(','));
  }
  const url=URL.createObjectURL(new Blob([lines.join('\r\n')+'\r\n'],{type:'text/csv;charset=utf-8'}));
  const a=document.createElement('a');a.href=url;a.download=filename+sessionId.replace(/:/g,'-')+'_'+selected.length+'-runs.csv';a.click();
  setTimeout(()=>URL.revokeObjectURL(url),3000);
}
el('pairCsv').onclick=()=>downloadRuns(runs.filter(r=>r.point===5 || r.point===6),'Team2_Vive_P5-P6_');
el('csv').onclick=()=>downloadRuns(runs,'Team2_Vive_AllPoints_');
selectSession(sessionId||new Date().toISOString());setInterval(tick,200);
</script></html>)HTML";
