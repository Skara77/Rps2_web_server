
(() => {
  const canvas = document.getElementById('mapCanvas');
  const ctx = canvas.getContext('2d');
  function resize(){
    const W = window.innerWidth - 360; const H = window.innerHeight;
    canvas.width = W; canvas.height = H - 32;
  }
  window.addEventListener('resize', resize); resize();

  let zoom = 1.0, rotateDeg = 0.0, anchor = {x:10,y:10};
  let mode = 'none'; let dragStart = null;
  let mapImg = null, mapMeta = null, baseScale = 2;
  let robotPose = null; let pathPts = []; let scanPts = [];

  const statusEl = document.getElementById('status');
  const viewInfo = document.getElementById('viewInfo');
  document.getElementById('btnNav').onclick = () => (mode='nav_goal');
  document.getElementById('btnPose').onclick = () => (mode='pose_est');
  document.getElementById('btnPan').onclick = () => (mode='none');
  document.getElementById('btnReset').onclick = () => { zoom=1; rotateDeg=0; anchor={x:10,y:10}; };
  document.getElementById('btnStop').onclick = () => fetch('/api/stop',{method:'POST'});
  document.getElementById('btnPause').onclick = () => fetch('/api/pause',{method:'POST'});
  document.getElementById('btnResume').onclick = () => fetch('/api/resume',{method:'POST'});
  document.querySelectorAll('.wpRow').forEach(row => {
    row.querySelector('.go').onclick = () => {
      const x = parseFloat(row.querySelector('.x').value);
      const y = parseFloat(row.querySelector('.y').value);
      const yawDeg = parseFloat(row.querySelector('.yaw').value);
      if (isFinite(x)&&isFinite(y)&&isFinite(yawDeg)){
        fetch('/api/goal',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({x,y,yaw:yawDeg*Math.PI/180})});
      }
    };
  });

  canvas.addEventListener('mousedown',(e)=>{ if (mode==='none'){dragStart={x:e.offsetX,y:e.offsetY};} else {dragStart=canvasToWorld(e.offsetX,e.offsetY);} });
  canvas.addEventListener('mousemove',(e)=>{ if (mode==='none'&&dragStart){ anchor.x += e.offsetX-dragStart.x; anchor.y += e.offsetY-dragStart.y; dragStart={x:e.offsetX,y:e.offsetY}; } });
  canvas.addEventListener('mouseup',(e)=>{
    if (mode!=='none'&&dragStart){ const endW = canvasToWorld(e.offsetX,e.offsetY); if (endW){ const yaw = Math.atan2(endW.y-dragStart.y, endW.x-dragStart.x); const payload={x:dragStart.x,y:dragStart.y,yaw}; const url = (mode==='nav_goal')?'/api/goal':'/api/initialpose'; fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});} }
    dragStart=null;
  });
  canvas.addEventListener('wheel',(e)=>{ e.preventDefault(); if (e.deltaY<0) zoom*=1.1; else zoom/=1.1; zoom=Math.min(Math.max(zoom,0.2),8.0); },{passive:false});

  function canvasToWorld(sx,sy){ if (!mapImg||!mapMeta) return null; const rx=sx-anchor.x, ry=sy-anchor.y; const bw=mapImg.width, bh=mapImg.height; const zw=bw*zoom, zh=bh*zoom; const cx=zw/2, cy=zh/2; const dx=rx-cx, dy=ry-cy; const ang=-rotateDeg*Math.PI/180; const ux=dx*Math.cos(ang)-dy*Math.sin(ang)+cx; const uy=dx*Math.sin(ang)+dy*Math.cos(ang)+cy; const bx=ux/zoom, by=uy/zoom; const res=mapMeta.resolution, h=mapMeta.height; const ox=mapMeta.origin.x, oy=mapMeta.origin.y; const cxcell=bx/baseScale; const cycell=h-(by/baseScale)-1; const wx=cxcell*res+ox; const wy=cycell*res+oy; return {x:wx,y:wy}; }

  function worldToScreen(wx,wy){ if (!mapImg||!mapMeta) return null; const res=mapMeta.resolution, h=mapMeta.height; const ox=mapMeta.origin.x, oy=mapMeta.origin.y; const cx=(wx-ox)/res; const cy=(wy-oy)/res; const px=Math.floor(cx*baseScale); const py=Math.floor((h-cy-1)*baseScale); const zx=px*zoom, zy=py*zoom; const bw=mapImg.width, bh=mapImg.height; const zw=bw*zoom, zh=bh*zoom; const cx0=zw/2, cy0=zh/2; const ang=rotateDeg*Math.PI/180; const dx=zx-cx0, dy=zy-cy0; const rx=dx*Math.cos(ang)-dy*Math.sin(ang)+cx0; const ry=dx*Math.sin(ang)+dy*Math.cos(ang)+cy0; return {sx:anchor.x+rx, sy:anchor.y+ry}; }

  function draw(){ ctx.clearRect(0,0,canvas.width,canvas.height); if (mapImg){ ctx.save(); ctx.translate(anchor.x,anchor.y); ctx.translate(mapImg.width*zoom/2, mapImg.height*zoom/2); ctx.rotate(rotateDeg*Math.PI/180); ctx.translate(-mapImg.width*zoom/2, -mapImg.height*zoom/2); ctx.drawImage(mapImg,0,0,mapImg.width*zoom,mapImg.height*zoom); ctx.restore(); }
    if (pathPts&&pathPts.length>=2){ ctx.strokeStyle='green'; ctx.lineWidth=2; ctx.beginPath(); for (let i=0;i<pathPts.length;i++){ const p=worldToScreen(pathPts[i][0],pathPts[i][1]); if (!p) continue; if (i===0) ctx.moveTo(p.sx,p.sy); else ctx.lineTo(p.sx,p.sy);} ctx.stroke(); }
    if (robotPose){ const p=worldToScreen(robotPose.x,robotPose.y); if (p){ const s=8,yaw=robotPose.yaw; const ax=p.sx+s*Math.cos(yaw), ay=p.sy-s*Math.sin(yaw); const bx=p.sx+s*Math.cos(yaw+140*Math.PI/180), by=p.sy-s*Math.sin(yaw+140*Math.PI/180); const cx=p.sx+s*Math.cos(yaw-140*Math.PI/180), cy=p.sy-s*Math.sin(yaw-140*Math.PI/180); ctx.fillStyle='red'; ctx.beginPath(); ctx.moveTo(ax,ay); ctx.lineTo(bx,by); ctx.lineTo(cx,cy); ctx.closePath(); ctx.fill(); } }
    if (scanPts&&scanPts.length){ ctx.fillStyle='red'; for (const s of scanPts){ const p=worldToScreen(s[0],s[1]); if (!p) continue; ctx.fillRect(p.sx-1,p.sy-1,2,2);} }
    viewInfo.textContent = `Zoom: ${zoom.toFixed(2)}x Rot: ${Math.round(rotateDeg)}°`; requestAnimationFrame(draw);
  }

  const wsUrl = (location.protocol==='https:'?'wss://':'ws://') + location.host + '/ws';
  const ws = new WebSocket(wsUrl);
  ws.onopen = () => statusEl.textContent='WebSocket connected';
  ws.onclose = () => statusEl.textContent='WebSocket closed';
  ws.onmessage = (ev) => { try { const msg = JSON.parse(ev.data); if (msg.map_png_b64 && (!mapImg || mapImg.src !== 'data:image/png;base64,'+msg.map_png_b64)){ const img=new Image(); img.onload=()=>{mapImg=img;}; img.src='data:image/png;base64,'+msg.map_png_b64; } if (msg.map_meta) mapMeta = msg.map_meta; if (msg.base_scale) baseScale = msg.base_scale; if (msg.pose) robotPose = msg.pose; if (msg.path) pathPts = msg.path; if (msg.scan) scanPts = msg.scan; } catch(e){} };
  draw();
})();
