/* Live telemetry and selected-pose plots. All data stays on the local machine. */
(() => {
  'use strict';
  const el = id => document.getElementById(id);
  const stateNames = {starting:'正在启动', running:'解算中', draining:'保存中',
                      complete:'已完成', stopped:'已停止', failed:'运行失败'};
  const modes = {live:'实时采集', 'bridge-replay':'数据回放', replay:'原生回放',
                 'reconstructed-full-cloud':'点云重建'};
  const number = n => Number.isFinite(n) ? n.toLocaleString('zh-CN') : '—';
  const unit = (n, suffix) => Number.isFinite(n) ? n.toFixed(1) + ' ' + suffix : '—';
  const line = '#54e4c2', violet = '#b599ff';
  let previous = null, sourceMode = null, fetching = false;
  let points = [], times = [], pathVersion = '';
  // Keep raw diagnostics in the run files; show a neutral message in the dashboard.
  window.viewerMessage = message => String(message || '').replace(/glim(?:_ros(?:node)?)?/gi, '定位引擎');

  function contextFor(id) {
    const canvas = el(id);
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const ratio = Math.min(devicePixelRatio || 1, 2);
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
    const ctx = canvas.getContext('2d');
    ctx.scale(ratio, ratio);
    ctx.font = '11px Consolas, monospace';
    ctx.fillStyle = '#94a7bf';
    ctx.strokeStyle = '#2a3748';
    ctx.lineWidth = 1;
    if (!points.length) {
      ctx.textAlign = 'center';
      ctx.font = '13px system-ui';
      ctx.fillText('等待位姿数据', w/2, h/2);
    }
    return {ctx, w, h};
  }

  function tickStep(span) {
    const rough = span / 5;
    const base = 10 ** Math.floor(Math.log10(rough));
    const multiple = rough / base;
    return base * (multiple <= 1 ? 1 : multiple <= 2 ? 2 : multiple <= 5 ? 5 : 10);
  }

  function gridLine(ctx,x1,y1,x2,y2) {
    ctx.beginPath();
    ctx.moveTo(x1,y1);
    ctx.lineTo(x2,y2);
    ctx.stroke();
  }

  function marker(ctx,x,y,color,radius,inside) {
    ctx.beginPath();
    ctx.arc(x,y,radius,0,2*Math.PI);
    ctx.lineWidth = 2;
    ctx.fillStyle = inside;
    ctx.fill();
    ctx.strokeStyle = color;
    ctx.stroke();
  }

  function drawXY() {
    const {ctx,w,h} = contextFor('xy');
    if (!points.length || w < 70 || h < 45) return;
    const xs = points.map(p => p[0]), ys = points.map(p => p[1]);
    const dx = Math.max(...xs) - Math.min(...xs), dy = Math.max(...ys) - Math.min(...ys);
    const scale = Math.min((w-62)/Math.max(dx,1),(h-43)/Math.max(dy,1));
    const cx = Math.min(...xs)+dx/2, cy = Math.min(...ys)+dy/2;
    const x = v => (w+20)/2+(v-cx)*scale, y = v => (h-14)/2-(v-cy)*scale;
    const step = tickStep(Math.max(w-40,h-28)/scale);
    const digits = Math.max(0,-Math.floor(Math.log10(step)));
    ctx.textAlign = 'center';
    for (let i=Math.ceil((cx-w/scale)/step); i<=(cx+w/scale)/step; i++) {
      const px = x(i*step);
      if (px<31 || px>w-12) continue;
      gridLine(ctx,px,8,px,h-21);
      ctx.fillText((i*step).toFixed(digits),px,h-5);
    }
    ctx.textAlign = 'right';
    for (let i=Math.ceil((cy-h/scale)/step); i<=(cy+h/scale)/step; i++) {
      const py = y(i*step);
      if (py<7 || py>h-22) continue;
      gridLine(ctx,29,py,w-6,py);
      ctx.fillText((i*step).toFixed(digits),23,py+4);
    }
    ctx.strokeStyle = line;
    ctx.lineWidth = 2.2;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    points.forEach(([a,b]) => ctx.lineTo(x(a),y(b)));
    ctx.stroke();
    marker(ctx,x(xs[0]),y(ys[0]),line,5.5,'#131c28');
    marker(ctx,x(xs.at(-1)),y(ys.at(-1)),'#131c28',4.5,'#ff9952');
  }

  function drawHeight() {
    const {ctx,w,h} = contextFor('height');
    if (!points.length || w<75 || h<50) return;
    const zs = points.map(p => p[2]);
    const low = Math.min(...zs,0), high = Math.max(...zs,0);
    const margin = Math.max(.01,(high-low)*.07);
    const min = low-margin, max = high+margin;
    const timed = times.length === points.length;
    const start = timed ? times[0] : 1, end = timed ? times.at(-1) : points.length;
    const x = i => 38+(w-55)*((timed ? times[i] : i+1)-start)/(end-start || 1);
    const y = z => 12+(h-37)*(max-z)/(max-min);
    ctx.textAlign = 'right';
    const rows = Math.min(4, Math.max(1,Math.floor((h-37)/25)));
    for (let i=0; i<=rows; i++) {
      const z = min+(max-min)*i/rows;
      gridLine(ctx,38,y(z),w-12,y(z));
      ctx.fillText(z.toFixed(Math.abs(max-min)<1 ? 2 : 1),32,y(z)+4);
    }
    ctx.textAlign = 'center';
    const ticks = Math.min(4,points.length-1);
    for (let i=0; i<=ticks; i++) {
      const j = Math.round(i*(points.length-1)/(ticks || 1));
      const value = timed ? times[j].toFixed(end-start<5 ? 1 : 0)+'s' : j+1;
      ctx.fillText(value,x(j),h-4);
    }
    ctx.beginPath();
    zs.forEach((v,i) => ctx.lineTo(x(i),y(v)));
    ctx.lineWidth = 2;
    ctx.strokeStyle = violet;
    ctx.stroke();
    ctx.lineTo(x(zs.length-1),h-25);
    ctx.lineTo(x(0),h-25);
    const fill = ctx.createLinearGradient(0,10,0,h-25);
    fill.addColorStop(0,'#ac8cff55');
    fill.addColorStop(1,'#ac8cff02');
    ctx.fillStyle = fill;
    ctx.fill();
    marker(ctx,x(zs.length-1),y(zs.at(-1)),'#131c28',4,violet);
  }

  function redraw() {
    drawXY();
    drawHeight();
  }
  window.iireRenderPath = (selection, stamps, version) => {
    const key = version + ':' + selection.length;
    if (version != null && key === pathVersion) return;
    pathVersion = key;
    points = selection;
    times = stamps.slice(0,points.length);
    window.iireCloud?.setPath(points);
    ['x','y','z'].forEach((axis,i) => {
      const n = points.at(-1)?.[i];
      el('pos-'+axis).textContent = Number.isFinite(n) ? n.toFixed(3) : '—';
    });
    redraw();
  };
  new ResizeObserver(redraw).observe(el('xy'));
  new ResizeObserver(drawHeight).observe(el('height'));

  function render(status) {
    previous = status;
    const mode = status.source_mode || sourceMode || status.mode;
    el('state').textContent = stateNames[status.state] || '等待数据';
    el('state').dataset.state = status.state;
    el('mode').textContent = modes[mode] || '本地解算';
    el('points').textContent = number(status.input_counts?.points);
    el('imu').textContent = number(status.input_counts?.imu);
    el('count').textContent = number(status.pose_count);
    el('hz').textContent = unit(status.output_frequency_hz,'Hz');
    el('latency').textContent = unit(status.ros_input_to_pose_p95_ms,'ms');
    el('summary').hidden = !['complete','stopped','failed'].includes(status.state);
    el('error').textContent = window.viewerMessage(status.error || status.quality_warning ||
      (mode==='replay' ? '原生回放仅用于排查，建议通过桥接回放查看轨迹。' : ''));
    window.iireTimeline?.updateStatus(status);
  }

  async function refresh() {
    if (fetching) return;
    fetching = true;
    try {
      const response = await fetch('status.json',{cache:'no-store'});
      if (!response.ok) throw new Error();
      render(await response.json());
    } catch {
      el('state').textContent = previous ? '连接中断' : '等待连接';
      el('state').dataset.state = previous ? 'failed' : 'starting';
    } finally {
      fetching = false;
    }
  }

  el('details').onclick = () => el('about').showModal();
  const fullscreen = el('fullscreen');
  fullscreen.hidden = !document.fullscreenEnabled;
  fullscreen.onclick = async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await el('workspace').requestFullscreen();
    } catch {
      fullscreen.title = '当前浏览器暂不支持全屏';
    }
  };
  document.addEventListener('fullscreenchange', () => {
    fullscreen.title = document.fullscreenElement ? '退出全屏' : '全屏显示';
    fullscreen.setAttribute('aria-label',fullscreen.title);
  });
  fetch('session.json').then(response => response.json()).then(session => {
    sourceMode = session.source_mode;
    if (previous) render(previous);
  }).catch(() => {});
  refresh();
  setInterval(refresh,500);
})();
