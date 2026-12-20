'use strict';
// The browser only reads files the operator picked. The Python importer verifies the patch again.
const $ = id => document.getElementById(id);
const view = $('view'), ctx = view.getContext('2d'), lens = $('loupe');
let run, at = 0, photo, boxes = [], history = [], drag, hover = -1, serial = 0, unsaved = false;
const stem = n => String(n).padStart(6, '0');
const warn = message => { $('prompt').textContent = message; };
const digest = async file => [...new Uint8Array(await crypto.subtle.digest('SHA-256', await file.arrayBuffer()))]
  .map(n => n.toString(16).padStart(2,'0')).join('');
const dirty = () => history.length > 0 || drag != null;
const same = (x,y) => x.every((n,i) => Math.abs(n - y[i]) < 1e-9);

function parse(text) {
  const result = [];
  for (const line of text.trim().split(/\r?\n/)) {
    if (!line.trim()) continue;
    const row = line.trim().split(/\s+/);
    const [x,y,w,h] = row.slice(1).map(Number);
    const box = [x-w/2, y-h/2, x+w/2, y+h/2];
    if (row.length !== 5 || row[0] !== '0' || !(w>0 && w<=1 && h>0 && h<=1) ||
        !box.every(n => n>=-1e-6 && n<=1+1e-6) || result.some(b=>same(b,box))) {
      throw Error('Invalid or repeated label. Check the session text files.');
    }
    result.push(box);
  }
  return result;
}
function encoded(items) {
  return items.map(([a,b,c,d]) => '0 '+[(c+a)/2,(d+b)/2,c-a,d-b].map(v=>v.toFixed(8)).join(' ')+'\n').join('');
}
async function openRun(list) {
  if (!list.length || ((unsaved || dirty()) && !confirm('Discard changes since the last export?'))) return;
  const files = new Map();
  for (const file of list) {
    const path = file.webkitRelativePath.split('/').slice(1).join('/');
    if (files.has(path)) throw Error('Duplicate file name in the session.');
    files.set(path, file);
  }
  const meta = files.get('session.json'), index = files.get('frames.jsonl');
  if (!meta || !index) throw Error('Choose one session directory containing session.json and frames.jsonl.');
  const info = JSON.parse(await meta.text());
  const rows = (await index.text()).trimEnd().split(/\r?\n/).map(s=>JSON.parse(s));
  if (info.version !== 1 || !/^[a-zA-Z0-9][a-zA-Z0-9_-]{0,79}$/.test(info.session)
      || info.expected !== rows.length || !rows.length || rows.length>10000) throw Error('Invalid or incomplete capture.');
  const reviewed = new Set();
  rows.forEach((row,i) => {
    if (row.frame!==i || !/^[0-9a-f]{64}$/.test(row.sha256?.left) ||
        !files.has('left/'+stem(i)+'.jpg') || !files.has('right/'+stem(i)+'.jpg')) throw Error('Incomplete pair at '+stem(i));
    if (files.has('labels/'+stem(i)+'.txt')) reviewed.add(i);
  });
  const hash = await digest(index);
  run = {files,info,rows,hash,reviewed,changes:new Map()};
  unsaved = false;
  history = []; drag = null;
  $('name').textContent = info.session;
  $('group').textContent = [info.scenario,info.group,info.split].join('  ·  ');
  $('seek').max = rows.length-1;
  $('bar').max = rows.length;
  await show(Math.max(0, rows.findIndex((_,i)=>!reviewed.has(i))));
}

async function show(i) {
  if (!run || i<0 || i>=run.rows.length) return;
  if (dirty()) {
    $('seek').value = at;
    warn('Accept or revert your edits before leaving this frame.');
    return;
  }
  const id = ++serial;
  photo?.close();
  photo = null; drag = null; at = i; boxes = []; hover = -1;
  $('empty').hidden = view.hidden = lens.hidden = true;
  warn('');
  update();
  try {
    const row = run.rows[i];
    const file = run.files.get('left/'+stem(i)+'.jpg');
    const label = run.files.get('labels/'+stem(i)+'.txt');
    const [sha,previous,text] = await Promise.all([digest(file), label ? digest(label):null, label ? label.text():'']);
    if (serial!==id) return;
    if (row.sha256.left!==sha) throw Error('Photo differs from its original capture.');
    const result = parse(run.changes.get(i)?.text ?? text);
    const bitmap = await createImageBitmap(file);
    if (serial!==id) {bitmap.close(); return;}
    row.previous = previous;
    row.original = text;
    boxes = result; photo = bitmap;
    view.hidden = false;
    resize();
    update();
  } catch(e) {
    if (serial===id) warn(stem(i)+' · '+e.message);
  }
}
function resize() {
  if (!photo) return;
  const parent = $('viewport');
  const scale = Math.min(parent.clientWidth/photo.width,parent.clientHeight/photo.height);
  const pixels = Math.min(devicePixelRatio,2);
  view.style.width = Math.floor(photo.width*scale)+'px';
  view.style.height = Math.floor(photo.height*scale)+'px';
  view.width = Math.round(photo.width*scale*pixels);
  view.height = Math.round(photo.height*scale*pixels);
  draw();
}
new ResizeObserver(resize).observe($('viewport'));
function rectangle([x,y],[u,v]) {return [Math.min(x,u),Math.min(y,v),Math.max(x,u),Math.max(y,v)];}
function draw() {
  if (!photo) return;
  const w = view.width, h = view.height;
  ctx.drawImage(photo,0,0,w,h);
  const unit = Math.min(2, devicePixelRatio);
  const rects = drag ? [...boxes,rectangle(drag.origin,drag.point)] : boxes;
  ctx.font = 'bold '+12*unit+'px system-ui';
  rects.forEach(([a,b,c,d],i) => {
    const color = i===hover || i===boxes.length ? '#7effe2' : '#ffcb3f';
    const x=a*w, y=b*h;
    ctx.strokeStyle='#15171bcc';
    ctx.lineWidth=3*unit;
    ctx.strokeRect(x,y,(c-a)*w,(d-b)*h);
    ctx.strokeStyle=color;
    ctx.lineWidth=1.7*unit;
    ctx.strokeRect(x,y,(c-a)*w,(d-b)*h);
    const label = String(i+1), width=ctx.measureText(label).width+9*unit;
    const top=Math.max(0,y-17*unit);
    ctx.fillStyle=color;
    ctx.fillRect(x,top,width,17*unit);
    ctx.fillStyle='#15171b';
    ctx.fillText(label,x+4*unit,top+13*unit);
  });
}
function magnify(x,y) {
  lens.hidden = !$('magnify').checked || view.clientWidth < 380;
  if (lens.hidden) return;
  lens.style.right = x>.55 && y<.5 ? 'auto':'10px';
  lens.style.left = x>.55 && y<.5 ? '10px':'auto';
  const g=lens.getContext('2d');
  const zoom=view.clientWidth/photo.width*3;
  g.fillStyle = '#14181c'; g.fillRect(0,0,170,170);
  g.drawImage(photo,85-x*photo.width*zoom,85-y*photo.height*zoom,photo.width*zoom,photo.height*zoom);
  g.beginPath(); g.moveTo(85,0);g.lineTo(85,170);g.moveTo(0,85);g.lineTo(170,85);
  g.strokeStyle='#15171b';g.lineWidth=3;g.stroke();
  g.strokeStyle='#ffcc41';g.lineWidth=1;g.stroke();
}
function coordinates(ev) {
  const r=view.getBoundingClientRect();
  return [(ev.clientX-r.left)/r.width,(ev.clientY-r.top)/r.height].map(n=>Math.max(0,Math.min(1,n)));
}
function change(newBoxes) {
  history.push(boxes);
  boxes = newBoxes; hover=-1; warn(''); update();
}
view.onpointerdown = ev => {
  if (!photo || ev.button!==0 || drag) return;
  view.setPointerCapture(ev.pointerId);
  const p=coordinates(ev);
  drag={id:ev.pointerId,origin:p,point:p};
  magnify(...p);
};
view.onpointermove = ev => {
  if (!photo) return;
  const p=coordinates(ev);
  if (drag && drag.id===ev.pointerId) {drag.point=p;draw();}
  magnify(...p);
};
view.onpointerleave=()=>{lens.hidden=true;};
view.onpointercancel = () => {drag=null;lens.hidden=true;draw();};
view.onpointerup = ev => {
  if (!drag || ev.pointerId!==drag.id) return;
  const box = rectangle(drag.origin,coordinates(ev));
  drag=null;lens.hidden=true;
  if ((box[2]-box[0])*photo.width<2 || (box[3]-box[1])*photo.height<2 || boxes.some(b=>same(b,box))) {
    draw();warn('Draw a distinct box at least two source pixels wide and tall.');return;
  }
  change([...boxes,box]);
};
view.oncontextmenu = ev => {
  ev.preventDefault();
  if (!photo || drag) return;
  const [x,y]=coordinates(ev);
  const i=boxes.findLastIndex(([a,b,c,d])=>a<=x && x<=c && b<=y && y<=d);
  if (i>=0) change(boxes.filter((_,k)=>k!==i));
};
function update() {
  if (!run) return;
  const n = run.rows.length;
  const reviewed=run.reviewed.has(at);
  $('frame').textContent=stem(at)+'.jpg';
  $('quality').textContent=!photo?'Loading…':dirty()?'Edited':reviewed?(boxes.length?'Reviewed':'Confirmed empty'):'Unreviewed';
  $('quality').className=photo && reviewed && !dirty()?'good':'';
  $('index').textContent=(at+1)+' / '+n;
  $('bar').value=run.reviewed.size;
  $('count').textContent=run.reviewed.size+' of '+n+' reviewed · '+run.changes.size+' in export';
  $('save').disabled=!run.changes.size || dirty();
  $('save').textContent=unsaved ? 'Export review *':'Export review';
  $('prev').disabled=at===0;
  $('next').disabled=at===n-1;
  $('seek').disabled=n===1;
  $('seek').value=at;
  $('skip').disabled=run.reviewed.size===n;
  $('undo').disabled=$('discard').disabled=!history.length;
  $('confirm').disabled=!photo || !boxes.length;
  $('negative').disabled=!photo || !!boxes.length;
  $('n').textContent=boxes.length;
  $('boxes').replaceChildren();
  boxes.forEach(([a,b,c,d],i)=>{
    const item=document.createElement('div'),size=document.createElement('span'),btn=document.createElement('button');
    item.className='object'; item.textContent=(i+1)+'  FUEL';
    size.textContent=Math.round((c-a)*photo.width)+' × '+Math.round((d-b)*photo.height);
    btn.textContent='×';btn.setAttribute('aria-label','Remove ball '+(i+1));
    btn.onclick=()=>change(boxes.filter((_,k)=>k!==i));
    item.onmouseenter=()=>{hover=i;draw();};
    item.onmouseleave=()=>{hover=-1;draw();};
    item.append(size,btn);$('boxes').append(item);
  });
  $('boxes').scrollTop=$('boxes').scrollHeight;
  draw();
}
function nextUnseen() {
  for (let k=1;k<run.rows.length;k++) {
    const i=(at+k)%run.rows.length;
    if (!run.reviewed.has(i)) return i;
  }
  return -1;
}
function accept(empty) {
  if (!photo || drag || empty!==!boxes.length) return;
  const row=run.rows[at], text=encoded(boxes);
  const past=run.changes.get(at);
  if (row.previous!==null && text===encoded(parse(row.original))) {
    run.changes.delete(at);
    if (past) unsaved=true;
  } else {
    run.changes.set(at,{frame:at,image_sha256:row.sha256.left,before_sha256:row.previous,text,confirmed_empty:empty});
    if (past?.text!==text) unsaved=true;
  }
  run.reviewed.add(at);
  history=[];
  const next=nextUnseen();
  if (next>=0) show(next);
  else {update();warn('Session reviewed. Export any changes to keep them.');}
}
$('save').onclick=()=>{
  if (!run || dirty() || !run.changes.size) return;
  const patch={version:'1086-fuel-review-v1',session:run.info.session,index_sha256:run.hash,
    changes:[...run.changes.values()].sort((a,b)=>a.frame-b.frame)};
  const link=document.createElement('a');
  link.href=URL.createObjectURL(new Blob([JSON.stringify(patch,null,2)+'\n'],{type:'application/json'}));
  link.download=run.info.session+'.review.json';link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),30000);
  unsaved=false;update();warn('Check the download, then import the review with python -m tools.fuel_review.');
};
$('choose').onclick=$('open').onclick=()=>$('folder').click();
$('folder').onchange=async ev=>{
  const files=[...ev.target.files];ev.target.value='';
  $('open').disabled=$('choose').disabled=true;
  try {await openRun(files);} catch(e) {warn(e.message);}
  finally {$('open').disabled=$('choose').disabled=false;}
};
$('prev').onclick=()=>show(at-1);
$('next').onclick=()=>show(at+1);
$('seek').oninput=ev=>show(Number(ev.target.value));
$('skip').onclick=()=>show(nextUnseen());
$('undo').onclick=()=>{if(history.length){boxes=history.pop();hover=-1;warn('');update();}};
$('discard').onclick=()=>{if(history.length){boxes=history[0];history=[];hover=-1;warn('');update();}};
$('confirm').onclick=()=>accept(false);
$('negative').onclick=()=>accept(true);
window.addEventListener('keydown',e=>{
  if (!run || drag || e.repeat) return;
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase()==='z') $('undo').click();
  else if (e.target.tagName==='INPUT') return;
  else if (e.key==='ArrowRight') $('next').click();
  else if (e.key==='ArrowLeft') $('prev').click();
  else if (e.key==='Enter' && e.target.tagName!=='BUTTON') $('confirm').click();
  else return;
  e.preventDefault();
});
window.addEventListener('beforeunload',e=>{if (unsaved || dirty()) {e.preventDefault();e.returnValue=true;}});
