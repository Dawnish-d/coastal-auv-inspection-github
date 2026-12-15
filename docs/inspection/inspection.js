'use strict';

const $ = selector => document.querySelector(selector);
const video = $('video');
const chapters = [...document.querySelectorAll('[data-sec]')];

// The short MP4 fits in memory. Blob playback also permits seeking on static
// servers that ignore the Range header, including Python's local HTTP server.
const movie = $('.chapters a').href;
let pendingTime = null;
video.addEventListener('loadedmetadata', () => {
  if (pendingTime !== null) {
    video.currentTime = pendingTime;
    pendingTime = null;
    video.play().catch(() => video.focus());
  }
});
if (location.protocol === 'file:') {
  video.src = movie;
} else {
  fetch(movie).then(response => {
    if (!response.ok) throw new Error(response.status);
    return response.blob();
  }).then(blob => {
    video.src = URL.createObjectURL(blob);
  }).catch(() => { video.src = movie; });
}

function markChapter() {
  const active = chapters.filter(button => Number(button.dataset.sec) <= video.currentTime).pop();
  chapters.forEach(button => button.setAttribute('aria-current', button === active));
}

for (const button of chapters) {
  button.onclick = () => {
    if (video.readyState === 0) {
      pendingTime = Number(button.dataset.sec);
      return;
    }
    video.currentTime = Number(button.dataset.sec);
    video.play().catch(() => video.focus());
  };
}
video.addEventListener('timeupdate', markChapter);
markChapter();

const {stops, track} = JSON.parse($('#data').textContent);
const notes = [
  '首柱挡在起点和第一目标之间。航行器向 +y 方向绕行，到点后把艏向调整到 90°。',
  '此时艏向为 −90°。对比左上角的彩色靶板，可以看到远处的红色明显变暗。',
  '航行器在冰底下方停住。随后同点 1.5 m 的目标被拒绝，艇体保持在约 4.5 m 深处。',
  '离开浮冰覆盖区域后，航行器在终点上浮到 2.4 m。平均光程是光线在水中走过的距离，与艇体深度不同。',
  '返航目标位于地图原点。艇体恢复水平，艏向回到 0°，保存最后一张巡检照片。'
];
const project = (x,y) => [72 + 26*x, 294 - 26*y];
const path = track.map(([,x,y]) => project(x,y).join(','));
$('#all').setAttribute('points',path.join(' '));

function selectStop(index) {
  const stop = stops[index];
  const end = track.findIndex(([time]) => time > stop.time);
  $('#done').setAttribute('points', path.slice(0,end < 0 ? track.length : end).join(' '));
  $('#station').textContent = (index+1)+' · '+stop.name;
  $('#timestamp').textContent = stop.time.toFixed(3)+' s';
  $('#depth').textContent = stop.goal[2].toFixed(1)+' m';
  $('#error').textContent = (stop.errors.xy*1000).toFixed(2)+' mm';
  $('#distance').textContent = stop.distance.toFixed(2)+' m';
  $('#raw').src = stop.file+'_raw.png';
  $('#processed').src = stop.file+'.png';
  $('#observation').textContent = notes[index];
  stops.forEach((_,i) => {
    $('#stops').children[i].setAttribute('aria-pressed', i === index);
    const marker = $('#points').children[i];
    marker.firstChild.setAttribute('fill', i === index ? '#ffc665' : '#122d3d');
    marker.lastChild.setAttribute('fill', i === index ? '#061623' : '#ebf7fa');
  });
}

function svgNode(tag, attributes) {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [key,value] of Object.entries(attributes)) el.setAttribute(key,value);
  return el;
}
stops.forEach((stop,i) => {
  const tab = document.createElement('button');
  tab.textContent = (i+1)+'  '+stop.name;
  tab.onclick = () => selectStop(i);
  $('#stops').append(tab);
  const [x,y] = project(...stop.goal);
  const marker = svgNode('g', {transform:'translate('+x+' '+y+')',cursor:'pointer'});
  const label = svgNode('text',{'text-anchor':'middle',y:5,'font-size':15,'font-weight':700});
  label.textContent = i+1;
  marker.append(svgNode('circle',{r:15,stroke:'#d7f1f8','stroke-width':1.4}),label);
  marker.onclick = tab.onclick;
  $('#points').append(marker);
});
selectStop(0);
