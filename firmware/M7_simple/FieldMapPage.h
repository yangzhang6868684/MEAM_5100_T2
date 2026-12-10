#pragma once
#include <Arduino.h>

// Generated from ViveCalibration/field_map.html by make_map_header.py. Edit the HTML, not this file.
// Top-down field map with the live Vive position; uses the /vive-events stream (no extra requests).
const char fieldMapPage[] PROGMEM = R"MAPHTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Team 2 field map · Vive</title>
<style>
  body{font:14px/1.45 system-ui,sans-serif;margin:16px;background:#f6f6f4;color:#111}
  h1{font-size:18px;margin:0 0 4px}
  .sub{color:#555;margin:0 0 10px}
  .row{display:flex;gap:16px;flex-wrap:wrap;align-items:flex-start}
  .card{background:#fff;border:1px solid #ddd;border-radius:8px;padding:12px}
  canvas{display:block;max-width:100%}
  #live{font:13px/1.5 ui-monospace,Consolas,monospace;white-space:pre}
  table{border-collapse:collapse;font-size:13px}
  th,td{border-bottom:1px solid #e6e6e6;padding:3px 8px;text-align:right}
  th:first-child,td:first-child{text-align:left}
  .ok{color:#0a7a3d}.warn{color:#b45309}.bad{color:#b91c1c}
  button,label{font:inherit}
  .legend span{display:inline-block;margin-right:14px}
  .dot{display:inline-block;width:10px;height:10px;border-radius:50%;vertical-align:middle;margin-right:4px}
</style>
</head>
<body>
<h1>Field map · top-down view · Vive readings</h1>
<p class="sub">Team frame in metres: u along the near short wall (C1 to C2), v along the long wall (C1 to C4).
Every label shows the field position and the Vive reading x / y in µs expected there with the current fit.</p>
<div class="row">
  <div class="card">
    <canvas id="map" width="1180" height="470"></canvas>
    <p class="legend">
      <span><i class="dot" style="background:#d6457a"></i>car now</span>
      <span><i class="dot" style="background:#2a78d6"></i>corner poses (chip position)</span>
      <span><i class="dot" style="background:#eb6834"></i>ramp points D1–D4</span>
      <span><i class="dot" style="background:#888"></i>grid point with Vive x / y</span>
      <span><i class="dot" style="background:#c9a24a"></i>high goals (dashed: navigation keep-out)</span>
      <span><b style="color:#c62828">▲</b><b style="color:#1565c0">▲</b> scoring poses (chip, nose direction; bar = safe window) and low-goal openings</span>
      <span style="color:#b91c1c">hatched: Vive weak zone</span>
    </p>
  </div>
  <div class="card" style="min-width:330px">
    <b>Car now</b>
    <div id="live">waiting for the robot…</div>
    <p>
      <button id="pause">Pause live update</button>
      <button id="clear">Clear trail</button>
      <button id="fitEdit">Set Vive fit</button>
    </p>
    <p><label><input type="checkbox" id="grid" checked> grid Vive values</label>
       <label><input type="checkbox" id="trailOn" checked> trail</label></p>
    <p id="fitInfo" class="sub"></p>
    <div id="navBox">
      <b>Go to Vive target</b>
      <p>X <input id="navX" type="number" min="1000" max="8000" style="width:5.5em">
         Y <input id="navY" type="number" min="1000" max="8000" style="width:5.5em"> µs
         <button id="navGo">Go</button>
         <button id="navStop" style="background:#a51515;color:#fff">STOP</button></p>
      <p id="navState" class="sub">Click the map or type a Vive reading, then Go. Floor only (no ramp):
      path at 100% duty, final correction at 50%.</p>
    </div>
    <b>Pointer</b>
    <div id="hover" style="font:13px ui-monospace,Consolas,monospace">move the pointer over the map</div>
  </div>
</div>
<div class="card" style="margin-top:16px">
  <b>Landmarks</b>
  <table id="tbl"></table>
  <p class="sub">Corner poses: _IN = claw on the wall ahead, right side on the wall; _OUT = turned left 90°, tail on the wall behind.
  “Measured” is the reading recorded for the current fit; “expected” is computed back from the fit.
  D1–D4 were taped on 2026-12-07 with the car at the ramp starts; their Vive values here are computed for the current fit.
  Scoring poses were measured on 2026-12-08 with the car pushed into each goal by hand: the Vive reading is the measured value,
  u and v are computed from it (rough for the two high goals, which are reached from the ramp top).</p>
</div>
<script>
const W=1.524, L=3.6576;                         // field size, metres
const RAMP={u:0.55, v0:0.34, v1:3.25};          // ramp + high-goal rail side (outer wall side)
// High goals: trays over the floor beside the rail (official field drawing, about ±3 cm). The car
// cannot pass under them or between them; the navigation keeps the chip out of u < 1.06, v 1.22–2.42.
const GOALS=[[1.35,1.70],[1.95,2.29]], GOAL_U=0.93, GOAL_KEEP={u:1.06,v0:1.22,v1:2.42};
// Scoring poses: Vive reading of the chip with the car pushed into each goal by hand (2026-12-08).
// [name, colour, Vive x, Vive y, nose heading in degrees (atan2(dv, du)), safe half window in m, on the ramp top]
// Low goals are openings in the end walls (red = near wall, blue = far wall; they are not mirrored).
// The two high-goal poses are on the ramp top, where the floor fit is biased: use their Vive readings.
// 2026-12-10 10:34: new fit again (readings had moved 3..10 cm overnight); the four marks below are the firmware's
// poses as readings of this fit. Red high was read again today and agrees within 1.3 cm.
// 2026-12-09: the base station moved, so the readings of 12-08 no longer point at the goals. Red low: middle of
// the two edges read today (6071/3937 and 6075/3837). The other three: the firmware's poses (ViveNav.h) as
// readings of today's fit; red high is the middle of the TA's boundary, the two blue ones are not re-marked.
const SCORE=[['red low goal','#c62828',5991,3857,-90,0.03,false],['blue low goal','#1565c0',1754,3827,90,0.03,false],
             ['red high goal','#c62828',4391,3170,0,0.04,true],['blue high goal','#1565c0',3332,3180,0,0.06,true]];
const LOW_HALF=0.064;                           // half width of a low-goal opening (12.7 cm, field drawing)
const WEAK={u:0.30, v0:0.6, v1:1.3};            // Vive usable only ~27 % here (ramp, near the outer wall)
// Fallback fit (2026-12-09 04:35, four OUT corner poses); replaced by /fit when the server has a newer one.
let H=[[0.014779,1.603686,0.890377],[-1.598017,-0.041208,1.585213],[-0.011614,-0.041938,1]];
let SAMPLES={C1_OUT:{x_us:6064,y_us:2842,chip_uv_m:[0.105,0.1074]},C2_OUT:{x_us:6040,y_us:4838,chip_uv_m:[1.4166,0.105]},C3_OUT:{x_us:1702,y_us:4939,chip_uv_m:[1.419,3.5502]},C4_OUT:{x_us:1643,y_us:2893,chip_uv_m:[0.1074,3.5526]}};
let fitTime='built-in';
const RAMP_PTS={D1:[0.119,3.327],D2:[0.446,3.314],D3:[0.113,0.344],D4:[0.440,0.334]};  // chip u, v
const ROUTE=[[0.25,0.25],[1.27,0.25],[1.27,3.40],[0.27,3.40],[0.27,0.25]];             // lap direction C1→C2→C3→C4→C1

const ang=us=>Math.tan((us-4067)*Math.PI/8333.3), us=a=>Math.atan(a)*8333.3/Math.PI+4067;
function toField(x,y){const a=ang(x),b=ang(y),w=H[2][0]*a+H[2][1]*b+H[2][2];
  return [(H[0][0]*a+H[0][1]*b+H[0][2])/w,(H[1][0]*a+H[1][1]*b+H[1][2])/w];}
function inv3(m){const [a,b,c]=m[0],[d,e,f]=m[1],[g,h,i]=m[2];
  const A=e*i-f*h,B=-(d*i-f*g),C=d*h-e*g,det=a*A+b*B+c*C;
  return [[A/det,-(b*i-c*h)/det,(b*f-c*e)/det],[B/det,(a*i-c*g)/det,-(a*f-c*d)/det],[C/det,-(a*h-b*g)/det,(a*e-b*d)/det]];}
function toVive(u,v){const Hi=inv3(H),a=Hi[0][0]*u+Hi[0][1]*v+Hi[0][2],b=Hi[1][0]*u+Hi[1][1]*v+Hi[1][2],w=Hi[2][0]*u+Hi[2][1]*v+Hi[2][2];
  return [Math.round(us(a/w)),Math.round(us(b/w))];}

// Drawing: v runs left to right, u runs top to bottom, so the outer wall and ramp are along the top
// and the view is a true top-down view (not mirrored). The Nikon camera stands at the left (C1–C2) end.
const cv=document.getElementById('map'), g=cv.getContext('2d');
const M={l:200,t:56,s:(cv.width-400)/L};   // wide side margins hold the corner-pose labels
const px=(u,v)=>[M.l+v*M.s, M.t+u*M.s];
const fromPx=(X,Y)=>[(Y-M.t)/M.s,(X-M.l)/M.s];
let trail=[], car=null, carRaw=null, paused=false, far=0, lastOk=0, tof=null, status='';

function text(t,x,y,color='#111',align='left',font='12px system-ui'){g.font=font;g.fillStyle=color;g.textAlign=align;g.fillText(t,x,y);}
function dot(u,v,color,r=4){const [x,y]=px(u,v);g.beginPath();g.arc(x,y,r,0,7);g.fillStyle=color;g.fill();return [x,y];}

function draw(){
  g.clearRect(0,0,cv.width,cv.height);
  const [x0,y0]=px(0,0),[x1,y1]=px(W,L);
  g.fillStyle='#f4f1ea';g.fillRect(x0,y0,x1-x0,y1-y0);
  // ramp side
  const [rx0,ry0]=px(0,RAMP.v0),[rx1,ry1]=px(RAMP.u,RAMP.v1);
  g.fillStyle='#ddd5c3';g.fillRect(rx0,ry0,rx1-rx0,ry1-ry0);
  text('ramp (floor fit is about 10 cm off on the ramp)',(rx0+rx1)/2,px(0.44,0)[1]+4,'#6b6252','center');
  g.strokeStyle='#8a7f6a';g.lineWidth=3;g.beginPath();g.moveTo(...px(RAMP.u,RAMP.v0));g.lineTo(...px(RAMP.u,RAMP.v1));g.stroke();
  text('high-goal rail  u ≈ 0.55',(rx0+rx1)/2,ry1+14,'#6b6252','center','11px system-ui');
  // high goals and the navigation keep-out round them
  {const [kx0,ky0]=px(RAMP.u,GOAL_KEEP.v0),[kx1,ky1]=px(GOAL_KEEP.u,GOAL_KEEP.v1);
   g.setLineDash([4,4]);g.strokeStyle='#8a5a00';g.lineWidth=1;g.strokeRect(kx0,ky0,kx1-kx0,ky1-ky0);g.setLineDash([]);
   for(const [v0,v1] of GOALS){const [gx0,gy0]=px(RAMP.u,v0),[gx1,gy1]=px(GOAL_U,v1);
     g.fillStyle='#c9a24a';g.fillRect(gx0,gy0,gx1-gx0,gy1-gy0);g.strokeStyle='#6b4e00';g.lineWidth=1.5;g.strokeRect(gx0,gy0,gx1-gx0,gy1-gy0);
     text('high goal',(gx0+gx1)/2,(gy0+gy1)/2+4,'#3d2c00','center','11px system-ui');}}
  // weak zone
  const [wx0,wy0]=px(0,WEAK.v0),[wx1,wy1]=px(WEAK.u,WEAK.v1);
  g.save();g.beginPath();g.rect(wx0,wy0,wx1-wx0,wy1-wy0);g.clip();g.strokeStyle='#b91c1c';g.lineWidth=1;
  for(let k=-200;k<400;k+=8){g.beginPath();g.moveTo(wx0+k,wy0);g.lineTo(wx0+k+120,wy0+120);g.stroke();}g.restore();
  text('Vive weak',(wx0+wx1)/2,wy0-3,'#b91c1c','center','11px system-ui');
  // metre grid
  g.strokeStyle='#d8d4c8';g.lineWidth=1;
  for(let v=0.5;v<L;v+=0.5){g.beginPath();g.moveTo(...px(0,v));g.lineTo(...px(W,v));g.stroke();
    text(v.toFixed(1),px(0,v)[0],y1+16,'#555','center','11px system-ui');}
  for(let u=0.5;u<W;u+=0.5){g.beginPath();g.moveTo(...px(u,0));g.lineTo(...px(u,L));g.stroke();
    text(u.toFixed(1),x0-8,px(u,0)[1]+4,'#555','right','11px system-ui');}
  text('v (m) →',(x0+x1)/2,y1+32,'#555','center');
  g.save();g.translate(x0-36,(y0+y1)/2);g.rotate(-Math.PI/2);text('← u (m)',0,0,'#555','center');g.restore();
  g.strokeStyle='#333';g.lineWidth=3;g.strokeRect(x0,y0,x1-x0,y1-y0);
  // walls and corners
  text('outer wall (u = 0)',(x0+x1)/2,y0-28,'#333','center');
  text('right long wall (u = 1.524)',(x0+x1)/2,y1+48,'#333','center');
  g.save();g.translate(x0-182,(y0+y1)/2);g.rotate(-Math.PI/2);text('near wall (v = 0) · Nikon camera end',0,0,'#333','center');g.restore();
  g.save();g.translate(x1+182,(y0+y1)/2);g.rotate(Math.PI/2);text('far wall (v = 3.658)',0,0,'#333','center');g.restore();
  for(const [n,u,v] of [['C1 (0, 0) start',0,0],['C2 (1.524, 0)',W,0],['C3 (1.524, 3.658)',W,L],['C4 (0, 3.658)',0,L]]){
    const [x,y]=px(u,v);text(n,x+(v?-4:4),y+(u?16:-8),'#111',v?'right':'left','bold 13px system-ui');}
  // lap direction
  g.strokeStyle='#1baf7a';g.lineWidth=1.5;g.setLineDash([6,5]);g.beginPath();
  ROUTE.forEach((p,i)=>{const q=px(...p);i?g.lineTo(...q):g.moveTo(...q);});g.stroke();g.setLineDash([]);
  for(let i=0;i<ROUTE.length-1;i++){const a=px(...ROUTE[i]),b=px(...ROUTE[i+1]),mx=(a[0]+b[0])/2,my=(a[1]+b[1])/2,
    t=Math.atan2(b[1]-a[1],b[0]-a[0]);g.save();g.translate(mx,my);g.rotate(t);g.fillStyle='#1baf7a';g.beginPath();
    g.moveTo(8,0);g.lineTo(-5,-5);g.lineTo(-5,5);g.fill();g.restore();}
  text('lap: C1 → C2 → C3 → C4 → C1, right side on the wall',px(0.86,1.83)[0],px(0.86,1.83)[1],'#147a56','center','11px system-ui');
  // grid Vive values
  if(document.getElementById('grid').checked)
    for(const u of [0.76,1.27])for(let v=0.4;v<L;v+=0.5){
      const [x,y]=dot(u,v,'#888',2.5),[vx,vy]=toVive(u,v);text(vx+' / '+vy,x,y-6,'#555','center','10.5px ui-monospace,Consolas,monospace');}
  // landmarks
  for(const [n,s] of Object.entries(SAMPLES)){const [u,v]=s.chip_uv_m,[x,y]=dot(u,v,'#2a78d6');
    // label in the side margin, joined to its dot by a thin line
    const right=v>L/2, lx=right?x1+14:x0-14, ly=(u<W/2?y0+10:y1-24)+(n.endsWith('_IN')?0:16);
    g.strokeStyle='rgba(42,120,214,.45)';g.lineWidth=1;g.beginPath();g.moveTo(x,y);g.lineTo(lx+(right?-4:4),ly-4);g.stroke();
    const [sx,sy]=s.x_us?[Math.round(s.x_us),Math.round(s.y_us)]:toVive(u,v);
    text(n.replace('_',' ')+'  '+sx+' / '+sy,lx,ly,'#1b4f91',right?'left':'right','11px ui-monospace,Consolas,monospace');}
  for(const [n,[u,v]] of Object.entries(RAMP_PTS)){const [x,y]=dot(u,v,'#eb6834'),[vx,vy]=toVive(u,v);
    const right=v>L/2, lx=right?x1+14:x0-14, ly=y0+(u>0.3?112:84);
    g.strokeStyle='rgba(235,104,52,.45)';g.lineWidth=1;g.beginPath();g.moveTo(x,y);g.lineTo(lx+(right?-4:4),ly-4);g.stroke();
    text(n+'  '+vx+' / '+vy,lx,ly,'#a8431b',right?'left':'right','11px ui-monospace,Consolas,monospace');}
  // low-goal openings and the measured scoring poses
  for(const [name,color,sx,sy,deg,half,ramp] of SCORE){
    const [u,v]=toField(sx,sy),th=deg*Math.PI/180,du=Math.cos(th),dv=Math.sin(th),[x,y]=px(u,v);
    if(!ramp){const wallV=dv<0?0:L;g.strokeStyle=color;g.lineWidth=7;g.beginPath();
      g.moveTo(...px(u-LOW_HALF,wallV));g.lineTo(...px(u+LOW_HALF,wallV));g.stroke();}
    // safe window: a bar across the nose direction
    g.strokeStyle=color;g.lineWidth=2;g.beginPath();g.moveTo(...px(u+dv*half,v-du*half));g.lineTo(...px(u-dv*half,v+du*half));g.stroke();
    // triangle pointing where the nose points (screen x follows v, screen y follows u)
    g.save();g.translate(x,y);g.rotate(Math.atan2(du,dv));g.fillStyle=color;g.beginPath();
    g.moveTo(11,0);g.lineTo(-6,-6);g.lineTo(-6,6);g.closePath();g.fill();g.strokeStyle='#fff';g.lineWidth=1;g.stroke();g.restore();
    const label=name+'  '+sx+' / '+sy, f='bold 11px ui-monospace,Consolas,monospace';
    if(ramp)text(label,x,y-20,color,'center',f);
    else text(label,x+(dv<0?14:-14),y+22,color,dv<0?'left':'right',f);}
  // navigation target
  if(target){const [x,y]=px(...target);g.strokeStyle='#1b6fd6';g.lineWidth=3;g.beginPath();
    g.moveTo(x-9,y-9);g.lineTo(x+9,y+9);g.moveTo(x-9,y+9);g.lineTo(x+9,y-9);g.stroke();
    text('target',x+12,y-8,'#1b4f91','left','bold 12px system-ui');}
  // trail and car
  if(document.getElementById('trailOn').checked&&trail.length>1){g.strokeStyle='rgba(214,69,122,.55)';g.lineWidth=2;g.beginPath();
    trail.forEach((p,i)=>{const q=px(...p);i?g.lineTo(...q):g.moveTo(...q);});g.stroke();}
  if(car){const [x,y]=px(...car),fresh=performance.now()-lastOk<1500;
    g.beginPath();g.arc(x,y,9,0,7);g.fillStyle=fresh?'#d6457a':'#bbb';g.fill();g.strokeStyle='#fff';g.lineWidth=2;g.stroke();
    text('u '+car[0].toFixed(2)+'  v '+car[1].toFixed(2),x+13,y+4,'#7d1d43','left','bold 12px system-ui');}
}

function table(){
  const rows=[['point','u (m)','v (m)','Vive x measured','Vive y measured','Vive x expected','Vive y expected']];
  for(const [n,s] of Object.entries(SAMPLES).sort()){const [u,v]=s.chip_uv_m,[ex,ey]=toVive(u,v);
    rows.push([n,u.toFixed(3),v.toFixed(3),s.x_us?Math.round(s.x_us):'–',s.y_us?Math.round(s.y_us):'–',ex,ey]);}
  for(const [n,[u,v]] of Object.entries(RAMP_PTS)){const [ex,ey]=toVive(u,v);rows.push([n+' (ramp start)',u.toFixed(3),v.toFixed(3),'–','–',ex,ey]);}
  for(const [n,,sx,sy,,half,ramp] of SCORE){const [u,v]=toField(sx,sy);
    rows.push([n+' (score, ±'+(half*100).toFixed(0)+' cm'+(ramp?', ramp top: u, v rough':'')+')',u.toFixed(3),v.toFixed(3),sx,sy,'–','–']);}
  for(const [n,u,v] of [['field centre',W/2,L/2],['mid right wall, chip 0.11 m off',W-0.107,L/2],['mid near wall, chip 0.11 m off',W/2,0.107],['mid far wall, chip 0.11 m off',W/2,L-0.107]]){
    const [ex,ey]=toVive(u,v);rows.push([n,u.toFixed(3),v.toFixed(3),'–','–',ex,ey]);}
  document.getElementById('tbl').innerHTML=rows.map((r,i)=>'<tr>'+r.map(c=>i?'<td>'+c+'</td>':'<th>'+c+'</th>').join('')+'</tr>').join('');
  document.getElementById('fitInfo').textContent='Fit: '+fitTime+' · '+Object.keys(SAMPLES).length+' poses';
}

function nearest(u,v){let best=null;for(const [n,p] of [...Object.entries(SAMPLES).map(([n,s])=>[n,s.chip_uv_m]),...Object.entries(RAMP_PTS)]){
  const d=Math.hypot(u-p[0],v-p[1]);if(!best||d<best[1])best=[n,d];}return best;}

// One reading: s = {vs: 2 locked / 1 sync only / 0 none, vx, vy, tof: [f, rf, rr] or null}
function update(s){
    tof=s.tof;carRaw=[s.vx,s.vy];
    const off=s.vs===2&&(([u,v])=>u<-0.05||u>W+0.05||v<-0.05||v>L+0.05)(toField(s.vx,s.vy));
    if(off){   // the chip sees the base station from outside the field (car on a bench, in a hand)
      car=null;trail=[];far=0;
      document.getElementById('live').innerHTML='<span class="warn">Car is not on the field</span>\nVive x / y   '+s.vx+' / '+s.vy+' µs';
      draw();return;}
    if(s.vs===2){const p=toField(s.vx,s.vy);
      // one far-off reading is an x/y swap; three in a row mean the car really moved
      if(!car||Math.hypot(p[0]-car[0],p[1]-car[1])<0.3||far>=2){car=p;far=0;lastOk=performance.now();
        if(!trail.length||Math.hypot(p[0]-trail[trail.length-1][0],p[1]-trail[trail.length-1][1])>0.01){trail.push(p);if(trail.length>1500)trail.shift();}
      }else far++;
      status='<span class="ok">Vive locked</span>';
    }else status='<span class="warn">Vive '+(s.vs===1?'sync only':'no signal')+'</span>';
    const onRamp=car&&car[0]<RAMP.u&&car[1]>RAMP.v0&&car[1]<RAMP.v1, n=car&&nearest(...car);
    document.getElementById('live').innerHTML=status+
      '\nVive x / y   '+s.vx+' / '+s.vy+' µs'+
      (car?'\nfield u, v   '+car[0].toFixed(3)+', '+car[1].toFixed(3)+' m':'')+
      (car?'\nto walls     outer '+(car[0]*100).toFixed(0)+'  right '+((W-car[0])*100).toFixed(0)+'  near '+(car[1]*100).toFixed(0)+'  far '+((L-car[1])*100).toFixed(0)+' cm':'')+
      (n?'\nnearest      '+n[0]+' ('+(n[1]*100).toFixed(0)+' cm)':'')+
      (tof?'\nToF f / rf / rr  '+tof.map(t=>t<0?'–':t).join(' / ')+' mm':'')+
      (onRamp?'\n<span class="warn">on the ramp side: position is only rough</span>':'');
  draw();
}
const noData=why=>{document.getElementById('live').innerHTML='<span class="bad">No robot data</span> ('+why+')\nConnect this device to the robot Wi-Fi.';draw();};

// Laptop server: ask the robot through the proxy. Every request counts as Wi-Fi use on the TopHat.
async function poll(){
  if(paused)return;
  try{
    const r=await fetch('/robot/calib-state',{cache:'no-store',signal:AbortSignal.timeout(1500)});
    if(!r.ok)throw new Error('robot not reachable');
    update(await r.json());
  }catch(e){noData(e.message);}
}
// Served by the robot itself (http://192.168.4.1/map): one open stream, no further requests.
function listen(){
  const es=new EventSource('/vive-events');
  es.addEventListener('vive',e=>{if(paused)return;const [x,y]=JSON.parse(e.data);update({vs:x&&y?2:0,vx:x,vy:y,tof:null});});
  es.addEventListener('nav',e=>{const [active,status,u,v,deg]=JSON.parse(e.data);
    $('navState').textContent=status+(active?' · estimate u '+u.toFixed(2)+' v '+v.toFixed(2)+' m, heading '+deg+'°':'');});
  es.onerror=()=>noData('stream closed, retrying');
}

// Vive navigation (robot page only): the board plans the path and drives; this page sends the target.
const $=id=>document.getElementById(id);
let target=null;
function showTarget(){const x=Number($('navX').value),y=Number($('navY').value);
  target=x>=1000&&y>=1000?toField(x,y):null;draw();}
async function post(path){const r=await fetch(path,{method:'POST',cache:'no-store'}),t=await r.text();
  if(!r.ok)throw new Error(t||'HTTP '+r.status);return t;}
$('navX').oninput=$('navY').oninput=showTarget;
cv.onclick=e=>{const r=cv.getBoundingClientRect(),k=cv.width/r.width,[u,v]=fromPx((e.clientX-r.left)*k,(e.clientY-r.top)*k);
  if(u<0||u>W||v<0||v>L)return;
  const [x,y]=toVive(u,v);$('navX').value=x;$('navY').value=y;showTarget();};
$('navGo').onclick=async()=>{
  const x=Math.round($('navX').value),y=Math.round($('navY').value);
  if(!(x>=1000&&y>=1000)){$('navState').textContent='Set a target first';return;}
  localStorage.setItem('navTarget',JSON.stringify([x,y]));
  try{
    await post('/stop');                                   // take control from any other page
    const token=JSON.parse(await post('/arm')).token, h=H.flat();
    await post('/fit?h='+h.slice(0,8).map(n=>(n/h[8]).toFixed(6)).join(','));
    await post('/goto?t='+token+'&x='+x+'&y='+y);
    $('navState').textContent='Started';
  }catch(err){$('navState').textContent=err.message;}
};
$('navStop').onclick=()=>post('/stop').then(()=>{$('navState').textContent='Stopped';}).catch(err=>{$('navState').textContent=err.message;});
window.addEventListener('keydown',e=>{if(e.code==='Space'&&e.target.tagName!=='INPUT'){e.preventDefault();$('navStop').onclick();}});

cv.onmousemove=e=>{const r=cv.getBoundingClientRect(),k=cv.width/r.width,[u,v]=fromPx((e.clientX-r.left)*k,(e.clientY-r.top)*k);
  if(u<0||u>W||v<0||v>L){document.getElementById('hover').textContent='outside the field';return;}
  const [x,y]=toVive(u,v);document.getElementById('hover').textContent='u '+u.toFixed(2)+'  v '+v.toFixed(2)+' m   →   Vive '+x+' / '+y+' µs';};
document.getElementById('pause').onclick=e=>{paused=!paused;e.target.textContent=paused?'Resume live update':'Pause live update';};
document.getElementById('clear').onclick=()=>{trail=[];draw();};
document.getElementById('grid').onchange=draw;document.getElementById('trailOn').onchange=draw;

// Laptop server: /fit holds the newest fit. On the robot there is no /fit: the built-in fit is used
// unless "Set Vive fit" stored a newer one in this browser (shared with the drive page).
async function loadFit(){
  try{const r=await fetch('/fit',{cache:'no-store'});
    if(r.ok){const f=await r.json();if(f.H){H=f.H;SAMPLES=f.samples;fitTime=f.created;table();draw();return true;}}}catch{}
  return false;
}
function storedFit(){
  try{const n=JSON.parse(localStorage.getItem('viveFitMap20261209'));
    if(n&&n.length===9){H=[n.slice(0,3),n.slice(3,6),n.slice(6,9)];fitTime='set in this browser';
      for(const s of Object.values(SAMPLES))s.x_us=s.y_us=null;}}catch{}   // old measured values no longer apply
}
document.getElementById('fitEdit').onclick=()=>{
  const t=prompt('Vive fit: 9 numbers of H, row by row (from data/vive_floor_fit_latest.json)',H.flat().join(', '));
  if(t===null)return;
  const n=(t.match(/-?\d+\.?\d*(e-?\d+)?/gi)||[]).map(Number);
  if(n.length!==9){alert('Need exactly 9 numbers');return;}
  localStorage.setItem('viveFitMap20261209',JSON.stringify(n));storedFit();car=null;trail=[];table();draw();
};
(async()=>{
  if(await loadFit()){
    document.getElementById('fitEdit').style.display='none';
    $('navBox').style.display='none';   // laptop copy: drive from the robot's own page
    setInterval(poll,250);          // pause it when SP matters
    setInterval(loadFit,30000);     // pick up a new fit without reloading
  }else{storedFit();table();listen();
    try{const t=JSON.parse(localStorage.getItem('navTarget'));if(t){$('navX').value=t[0];$('navY').value=t[1];}}catch{}
    showTarget();}
})();
</script>
</body>
</html>
)MAPHTML";
