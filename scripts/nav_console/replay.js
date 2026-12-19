"use strict";
const $ = s => document.querySelector(s);
const canvas = $("canvas"), ctx = canvas.getContext("2d"), slider = $("input");
const {runs, walls} = window.REPLAY;
const teal = "#52e2c9", orange = "#ffbf6b";
let run, t, end, last, frame;

function draw() {
  const {width:w, height:h} = canvas.getBoundingClientRect();
  const scale = Math.min(w/4.15, h/2.55);
  const X = x => w/2 + (x-1.55)*scale, Y = y => h/2 - y*scale;
  const row = run.rows.findLast(r => r[0] <= t);
  const [,x,y,yaw,speed,v,contact] = row;
  const reason = run.events.findLast(e => e[0] <= t)?.[1];
  const status = contact ? "发生接触" : t >= end ? "到达终点" :
    reason === "crossing" ? (run.scene === "chair" ? "误判横穿 · 让行" : "横穿让行") :
    reason === "scan unavailable" ? "扫描或位姿暂不可用" :
    Math.abs(speed) < .005 ? "静止" : speed < 0 ? "倒车" : "行驶中";
  $("#status").textContent = status;
  $("#status").style.color = contact ? "#ff736f" : status === "行驶中" ? teal : orange;
  $("#speed").textContent = '车速 ' + speed.toFixed(2) + ' m/s　指令 ' + v.toFixed(2) + ' m/s';
  $("#time").textContent = t.toFixed(2) + ' / ' + end.toFixed(2) + ' s';
  slider.value = t;
  ctx.clearRect(0,0,w,h);
  function box(u,z,a,b,color) {
    ctx.fillStyle=color;
    ctx.fillRect(X(u-a/2),Y(z+b/2),a*scale,b*scale);
  }
  for (let i=-10;i<=15;i++) {
    box(i/2,0,1/scale,10,"#20323f");
    box(1.55,i/2,12,1/scale,"#20323f");
  }
  for (const [u,z,r] of walls) box(u+r/2,z+r/2,r+.002,r+.002,"#496174");
  function path(future) {
    ctx.beginPath();
    for (const [time,u,z] of run.rows) {
      if (future ? time >= row[0] : time <= row[0]) ctx.lineTo(X(u),Y(z));
    }
    ctx.strokeStyle = future ? "#9eb1c3" : teal;
    ctx.setLineDash(future ? [6,6] : []);
    ctx.lineWidth=3;
    ctx.stroke();
    ctx.setLineDash([]);
  }
  path(true); path(false);
  ctx.font="13px system-ui"; ctx.textAlign="center";
  for (const [u,z,label] of [[0,0,'起点'],[...run.goal,'目标']]) {
    ctx.beginPath(); ctx.arc(X(u),Y(z),7,0,Math.PI*2);
    ctx.strokeStyle=teal; ctx.stroke();
    ctx.fillStyle="#e8f1f8"; ctx.fillText(label,X(u),Y(z)+34);
  }
  if (run.scene === "chair") {
    box(1.64,.19,.43,.43,"#ffbf6b55");
    for (const u of [1.45,1.83]) for (const z of [0,.38]) box(u,z,.045,.045,orange);
  } else {
    const z=-.91+Math.min(1.38,Math.max(0,t-8)*.18);
    box(1.55,0,.003,1.82,"#ffbf6b55");
    box(1.55,z,.32,.32,contact ? "#ff736f" : orange);
  }
  ctx.save();
  ctx.translate(X(x),Y(y)); ctx.rotate(-yaw); ctx.scale(scale,scale);
  ctx.fillStyle=teal; ctx.fillRect(-.033,-.0915,.28,.183);
  ctx.fillStyle="#0a2931";
  ctx.beginPath(); ctx.moveTo(.206,0); ctx.lineTo(.07,.065); ctx.lineTo(.07,-.065); ctx.fill();
  ctx.restore();
  ctx.fillStyle="#adc1d2"; ctx.fillRect(16,h-15,scale/2,2);
  ctx.fillText("0.5 m",16+scale/4,h-22);
}
function pause() {
  cancelAnimationFrame(frame); frame=null;
  $("#play").textContent = t >= end ? "重播" : "播放";
}
function tick(now) {
  t=Math.min(end,t+(now-last)*Number($("select").value)/1000);
  last=now;
  draw();
  if(t>=end) pause();
  else frame=requestAnimationFrame(tick);
}
function seek(time) {
  t=time; pause(); draw();
}
function resize() {
  canvas.width=canvas.clientWidth*devicePixelRatio;
  canvas.height=canvas.clientHeight*devicePixelRatio;
  ctx.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);
  draw();
}
function choose(i) {
  run=runs[i];
  end=run.rows.at(-1)[0]; slider.max=end;
  document.querySelectorAll("nav button").forEach((b,j)=>b.setAttribute("aria-pressed",i===j));
  $("#summary").textContent='全程 '+run.length.toFixed(2)+' m　终点误差 '+(100*run.error).toFixed(1)+' cm　接触 '+run.contacts+' 帧';
  $("#note").textContent=[
    "横穿物从第 8 秒开始移动。小车让行后继续前进，本次车身矩形最小估算间距约 13.3 cm。",
    "静态四腿椅。小车绕行通过，约第 9 秒误判横穿一次，持续约 0.35 秒。",
    "原方案在第 13.76 至 14.05 秒之间记录到 4 帧接触。到达终点仍判为避障失败。"
  ][i];
  $("#jump").onclick=()=>seek([12,9.1,13.76][i]);
  seek([8,7,11][i]);
}
runs.forEach((r,i)=>{
  const b=document.createElement("button");
  b.textContent=r.label; b.onclick=()=>choose(i); $("nav").append(b);
});
$("#play").onclick=()=>{
  if(frame) return pause();
  if(t>=end) t=0;
  last=performance.now(); $("#play").textContent="暂停"; frame=requestAnimationFrame(tick);
};
$("#reset").onclick=()=>seek(0);
slider.oninput=()=>seek(Number(slider.value));
window.addEventListener("resize",resize);
document.addEventListener("visibilitychange",()=>{if(document.hidden) pause()});
choose(0); resize();
