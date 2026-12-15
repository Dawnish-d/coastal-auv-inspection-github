'use strict';

const $ = selector => document.querySelector(selector);
const canvas = $('canvas'), ctx = canvas.getContext('2d');
const root = '../../src/coastal_auv/';
const numbers = node => node.textContent.trim().split(/\s+/).map(Number);
const xml = text => new DOMParser().parseFromString(text, 'application/xml');
const colors = ['#58e2d1', '#ffbb57', '#a8b6ff'];
const group = i => i < 4 ? 0 : i < 6 ? 1 : 2;
const angles = [-0.32, 0.94];
let [az, el] = angles;
let motors, faces, matrix, log, mode = 0, tags = true, pointer;
const modes = ['布局', '前进', '左移', '上浮', '横滚 +', '俯仰 +', '偏航 +', '仿真记录'];

const embedded = $('#inputs') && JSON.parse($('#inputs').textContent);
async function read(path) {
  if (embedded) return embedded[path];
  const response = await fetch(path);
  if (!response.ok) throw new Error(path);
  return response.text();
}

// Reader for the supplied Z-up COLLADA mesh with one matrix per part.
function hull(dae, visual) {
  const [tx, ty, tz, , , yaw] = numbers(visual.querySelector('pose'));
  const scale = numbers(visual.querySelector('scale'))[0] * Number(dae.querySelector('unit').getAttribute('meter'));
  const triangles = [];
  for (const part of dae.querySelectorAll('visual_scene node')) {
    const transform = numbers(part.querySelector('matrix'));
    const mesh = dae.querySelector(part.querySelector('instance_geometry').getAttribute('url'));
    const xyz = numbers(mesh.querySelector('source float_array'));
    const points = [];
    for (let i = 0; i < xyz.length; i += 3) {
      const x = (xyz[i] + transform[3]) * scale;
      const y = (xyz[i+1] + transform[7]) * scale;
      const z = (xyz[i+2] + transform[11]) * scale;
      points.push([tx + x*Math.cos(yaw) - y*Math.sin(yaw), ty + x*Math.sin(yaw) + y*Math.cos(yaw), tz + z]);
    }
    const indices = numbers(mesh.querySelector('triangles p'));
    const stride = mesh.querySelectorAll('triangles input').length;
    const base = part.id === 'Body' ? [248, 157, 41] : [108, 145, 160];
    for (let k = 0; k < indices.length; k += 3*stride) {
      const vertices = [0,1,2].map(j => points[indices[k + j*stride]]);
      triangles.push({vertices, base});
    }
  }
  return triangles;
}

// Orthographic projection. Depth increases towards the observer.
function viewScale() {
  const extent = (.65*Math.abs(Math.sin(az)) + .3*Math.abs(Math.cos(az))) * Math.abs(Math.sin(el));
  return Math.min(660, 238/extent, 338/(Math.abs(Math.sin(az)*Math.sin(el)) || .01));
}

function project([x,y,z]) {
  const u = x*Math.cos(az) - y*Math.sin(az);
  const v = x*Math.sin(az) + y*Math.cos(az);
  const scale = viewScale();
  return [900 + scale*u, 395 - scale*(v*Math.sin(el)+z*Math.cos(el)), z*Math.sin(el)-v*Math.cos(el)];
}

function paintHull() {
  const visible = [];
  for (const {vertices, base} of faces) {
    const [a,b,c] = vertices.map(project);
    const [x,y,z] = b.map((v,i) => v-a[i]);
    const [u,v,w] = c.map((v,i) => v-a[i]);
    const nz = y*u-x*v;
    if (nz <= 0) continue;
    const nx = (z*v-y*w)*viewScale(), ny = (x*w-z*u)*viewScale();
    const n = Math.hypot(nx, ny, nz);
    const light = .43 + .61*Math.max(0, (-nx*.35-ny*.73+nz*.58)/n);
    const spec = 72*Math.max(0, (-nx*.2-ny*.41+nz*.89)/n)**26;
    visible.push({points:[a,b,c], depth:a[2]+b[2]+c[2],
      color:'rgb('+base.map(k => Math.round(k*light+spec)).join(',')+')'});
  }
  ctx.lineWidth = 1.1;
  ctx.lineJoin = 'round';
  for (const {points:[a,b,c],color} of visible.sort((p,q) => p.depth-q.depth)) {
    ctx.beginPath();
    ctx.moveTo(a[0],a[1]); ctx.lineTo(b[0],b[1]); ctx.lineTo(c[0],c[1]);
    ctx.closePath();
    ctx.fillStyle = ctx.strokeStyle = color;
    ctx.fill(); ctx.stroke();
  }
}

function text(str, x, y, size, color, align='left', weight=600) {
  ctx.fillStyle = color;
  ctx.font = weight+' '+size+'px "Segoe UI", "Microsoft YaHei", sans-serif';
  ctx.textAlign = align;
  ctx.textBaseline = 'middle';
  ctx.fillText(str,x,y);
}

function line(x,y,u,v,color,width=2) {
  ctx.beginPath(); ctx.moveTo(x,y); ctx.lineTo(u,v);
  ctx.strokeStyle=color; ctx.lineWidth=width; ctx.stroke();
}

function circle(x,y,r,fill,stroke,width=3) {
  ctx.beginPath(); ctx.arc(x,y,r,0,2*Math.PI);
  ctx.fillStyle=fill; ctx.fill();
  ctx.lineWidth=width; ctx.strokeStyle=stroke; ctx.stroke();
}

function drawMotor({pos, axis}, i, thrust) {
  const [x,y] = project(pos);
  const color = colors[group(i)];
  const amount = mode ? thrust[i] : 1;
  const active = Math.abs(amount) >= .005;
  const ink = active ? color : '#9cb0bb';
  if (!tags) return;
  const [endX,endY] = project(pos.map((p,j) => p+axis[j]*Math.sign(amount)));
  const dx = endX-x, dy = endY-y;
  if (active && Math.hypot(dx,dy) > 40) {
    ctx.save(); ctx.translate(x,y); ctx.rotate(Math.atan2(dy,dx));
    const len = mode ? 61 + 53*Math.min(1, Math.abs(amount)/10) : 89;
    line(0,0,len-13,0,'#082033',12);
    line(0,0,len-13,0,ink,6);
    ctx.beginPath(); ctx.moveTo(len,0); ctx.lineTo(len-23,-13);
    ctx.lineTo(len-23,13); ctx.closePath();
    ctx.strokeStyle='#082033'; ctx.lineWidth=3; ctx.stroke();
    ctx.fillStyle=ink; ctx.fill(); ctx.restore();
  } else if (active) {
    circle(x,y,44,'#0d2436',ink,3);
    text((project(axis)[2]*amount > 0 ? '⊙' : '⊗'),x+64,y,40,ink,'center');
  }
  circle(x,y,36,'#081d2b','#081d2b',8);
  circle(x,y,34,active ? ink : '#10283a',ink);
  text('T'+i,x,y,31,active ? '#071c2c' : ink,'center',700);
}

function render() {
  const background = ctx.createLinearGradient(0,0,1800,850);
  background.addColorStop(0,'#10354b'); background.addColorStop(1,'#081d2d');
  ctx.fillStyle=background; ctx.fillRect(0,0,1800,850);
  for (let x=0; x<1800; x+=50) line(x,0,x,850,'#ffffff08',1);
  for (let y=0; y<850; y+=50) line(0,y,1800,y,'#ffffff08',1);
  text('COASTAL   /   AUV',62,65,29,'#85d6df');
  text(mode ? modes[mode] : '八推进器布局',60,125,48,'#f3f9ff');
  text('艇体坐标系   /   '+(mode ? '指令方向' : '正推力方向'),1736,65,28,'#bed6df','right',400);
  paintHull();

  const thrust = Array(8).fill(0);
  const note = $('#note');
  $('#replay').hidden = mode !== 7;
  if (mode === 7) {
    const [time,state,depth,...samples] = log[Number($('#time').value)];
    thrust.splice(0,8,...samples.map(Number));
    note.textContent = time+' s  ·  '+state+'  ·  水深 '+depth+' m  ·  控制器指令（N）';
  } else if (mode) {
    // For this symmetric layout B Bᵀ is diagonal. Its inverse only scales each row.
    const row = matrix[mode-1];
    const factor = (mode <= 3 ? 20 : 10) / row.reduce((a,x)=>a+x*x,0);
    row.forEach((v,i) => thrust[i] = v*factor);
    note.textContent = ['','纵向两路同推，合力沿 +x。','横向两路同推，合力沿 +y。',
      '四路垂向同推，合力沿 +z。','左舷上推，右舷下推，绕 +x 轴转动。',
      '艏部下推，艉部上推，绕 +y 轴转动。','两组水平推进器分别差推，艇艏向左转。'][mode];
  } else {
    note.textContent = '箭头标出正推力方向。选择一个动作，看哪些通道同推、反推或停用。';
  }
  motors.forEach((m,i)=>drawMotor(m,i,thrust));
  const [bx,by] = project([1.055,0,0]);
  if (Math.abs(Math.sin(az))<.68 && el>.5)
    text('艇艏',bx,by,30,'#f4fafd','center');
  line(62,751,1738,751,'#436074');
  ['T0–T3    垂向  /  升降、横滚、俯仰','T4–T5    纵向  /  进退、偏航','T6–T7    横向  /  侧移、偏航'].forEach((label,i)=>{
    const x=[62,703,1240][i];
    circle(x+11,799,10,colors[i],colors[i]);
    text(label,x+40,800,31,'#e8f3f8');
  });
  $('#values').replaceChildren(...thrust.map((v,i)=>{
    const box=document.createElement('div');
    box.style.color=colors[group(i)];
    box.append('T'+i,document.createElement('br'),mode ? (Math.abs(v)<.005 ? '0.00' : v.toFixed(2)) : '—');
    return box;
  }));
}

async function init() {
  const [sdf, allocation, samples] = await Promise.all([
    read(root+'worlds/coastal.sdf'), read(root+'config/allocation.json'), read('../data/thrust.csv')
  ]);
  const auv=xml(sdf).querySelector('model[name="auv"]');
  const visual=auv.querySelector('visual[name="hull"]');
  faces=hull(xml(await read(root+'worlds/'+visual.querySelector('uri').textContent)),visual);
  matrix=JSON.parse(allocation).matrix;
  motors=matrix[0].map((_,i)=>({
    pos:numbers(auv.querySelector('link[name="thruster_'+i+'"] pose')).slice(0,3),
    axis:numbers(auv.querySelector('joint[name="thruster_joint_'+i+'"] axis xyz'))
  }));
  log=samples.trim().split(/\r?\n/).slice(1).map(line=>line.split(','));
  $('#time').max=log.length-1;
  $('#time').value=log.findIndex(row=>row[1]==='NAVIGATING');
  $('#time').oninput=render;
  modes.forEach((label,i)=>{
    const button=document.createElement('button');
    button.textContent=label;
    button.setAttribute('aria-pressed',i===0);
    button.onclick=()=>{
      $('.axes [aria-pressed=true]').setAttribute('aria-pressed',false);
      button.setAttribute('aria-pressed',true);
      mode=i; tags=true; $('#tags').setAttribute('aria-pressed',true); render();
    };
    $('.axes').append(button);
  });
  $('#tags').onclick=()=>{tags=!tags; $('#tags').setAttribute('aria-pressed',tags); render()};
  $('#top').onclick=()=>{az=0; el=Math.PI/2; render()};
  $('#side').onclick=()=>{az=0; el=.56; render()};
  canvas.ondblclick=$('#iso').onclick=()=>{[az,el]=angles; render()};
  canvas.onpointerdown=e=>{
    canvas.setPointerCapture(e.pointerId); pointer=[e.clientX,e.clientY,az,el];
  };
  canvas.onlostpointercapture=()=>pointer=null;
  canvas.onpointermove=e=>{
    if (!pointer) return;
    az=pointer[2]+(e.clientX-pointer[0])*5/canvas.clientWidth;
    el=Math.min(Math.PI/2,Math.max(-Math.PI/2,pointer[3]+(e.clientY-pointer[1])*4/canvas.clientHeight));
    render();
  };
  render();
}
init().catch(err=>{
  $('#note').textContent='加载失败。请在仓库根目录运行 python3 -m http.server 8000 --bind 127.0.0.1，再打开 http://127.0.0.1:8000/docs/model/ 。';
  console.error(err);
});
