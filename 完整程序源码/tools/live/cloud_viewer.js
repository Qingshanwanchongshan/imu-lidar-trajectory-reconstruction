/* Local WebGL point cloud renderer. No external scripts or data uploads. */
(() => {
  'use strict';
  const canvas = document.getElementById('cloud');
  const info = document.getElementById('cloud-info');
  const gl = canvas.getContext('webgl', {antialias: true, alpha: true});
  if (!gl) {
    info.textContent = '当前浏览器无法启用 WebGL；请用支持 WebGL 的浏览器打开本页查看三维点云。';
    canvas.dataset.renderer = 'unavailable';
    return;
  }
  const vertexSource = `
    attribute vec3 position;
    uniform vec3 origin, center, right, up, back;
    uniform float distance, aspect, pointSize, zLow, zHigh;
    uniform bool heightColor;
    uniform vec3 color;
    varying vec3 pointColor;
    void main() {
      vec3 p = position - origin - center;
      vec3 v = vec3(dot(p, right), dot(p, up), dot(p, back) - distance);
      float focal = 2.41421356;
      float near = 0.02, far = 2000.0;
      gl_Position = vec4(v.x * focal / aspect, v.y * focal,
        -(far + near) / (far - near) * v.z - 2.0 * far * near / (far - near), -v.z);
      gl_PointSize = pointSize;
      float t = clamp((position.z - origin.z - zLow) / max(zHigh - zLow, 0.1), 0.0, 1.0);
      vec3 low = vec3(0.38, 0.52, 1.0), middle = vec3(0.16, 0.85, 0.70), high = vec3(1.0, 0.81, 0.40);
      pointColor = heightColor ? (t < 0.5 ? mix(low, middle, t * 2.0) : mix(middle, high, (t - 0.5) * 2.0)) : color;
    }`;
  const fragmentSource = `
    precision mediump float;
    uniform bool roundPoint;
    varying vec3 pointColor;
    void main() {
      if (roundPoint && length(gl_PointCoord - vec2(0.5)) > 0.5) discard;
      gl_FragColor = vec4(pointColor, 1.0);
    }`;

  function shader(type, source) {
    const result = gl.createShader(type);
    gl.shaderSource(result, source);
    gl.compileShader(result);
    if (!gl.getShaderParameter(result, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(result));
    return result;
  }
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, vertexSource));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, fragmentSource));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  const attribute = gl.getAttribLocation(program, 'position');
  const uniforms = {};
  for (const name of ['origin', 'center', 'right', 'up', 'back', 'distance', 'aspect',
                       'pointSize', 'zLow', 'zHigh', 'heightColor', 'color', 'roundPoint']) {
    uniforms[name] = gl.getUniformLocation(program, name);
  }
  const cloudBuffer = gl.createBuffer();
  const pathBuffer = gl.createBuffer();
  const gridBuffer = gl.createBuffer();
  let cloudPositions = new Float32Array(0), path = new Float32Array(0);
  let mapCount = 0, currentCount = 0, gridCount = 0, revision = 0;
  let origin = [0, 0, 0], center = [0, 0, 0], bounds = null;
  let yaw = -Math.PI / 3, pitch = Math.PI / 4, distance = 15;
  let fitted = false, autoFit = true, fittedCount = 0, pendingDraw = false, fetching = false;
  let generation = 0, activeRequest = null, loadedKey = '';
  let fullCoverage = false;
  let drag = null, zLow = -2, zHigh = 2;
  canvas.dataset.renderer = 'webgl';

  function upload(buffer, positions) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, positions, gl.DYNAMIC_DRAW);
  }

  function basis() {
    const sy = Math.sin(yaw), cy = Math.cos(yaw), sp = Math.sin(pitch), cp = Math.cos(pitch);
    return {right: [-sy, cy, 0], up: [-sp * cy, -sp * sy, cp], back: [cp * cy, cp * sy, sp]};
  }

  function drawAxes(axes) {
    const ctx = document.getElementById('axes').getContext('2d');
    ctx.clearRect(0, 0, 160, 160);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.font = 'bold 22px Consolas,monospace';
    ctx.lineWidth = 4;
    for (const i of [0,1,2]) {
      const x = axes.right[i], y = -axes.up[i];
      if (Math.hypot(x,y) < .16) continue;
      ctx.strokeStyle = ctx.fillStyle = ['#ff907e','#54e4c2','#87acff'][i];
      ctx.beginPath();
      ctx.moveTo(80,80);
      ctx.lineTo(80+x*48,80+y*48);
      ctx.stroke();
      ctx.fillText('XYZ'[i],80+x*65,80+y*65);
    }
  }

  function drawBatch(buffer, mode, first, count, color, heightColor, pointSize, objectOrigin) {
    if (!count) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.enableVertexAttribArray(attribute);
    gl.vertexAttribPointer(attribute, 3, gl.FLOAT, false, 0, 0);
    gl.uniform3fv(uniforms.origin, objectOrigin);
    gl.uniform3fv(uniforms.color, color);
    gl.uniform1i(uniforms.heightColor, heightColor);
    gl.uniform1i(uniforms.roundPoint, mode === gl.POINTS);
    gl.uniform1f(uniforms.pointSize, pointSize);
    gl.drawArrays(mode, first, count);
  }

  function draw() {
    pendingDraw = false;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.round(canvas.clientWidth * ratio), height = Math.round(canvas.clientHeight * ratio);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    gl.viewport(0, 0, width, height);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    const axes = basis();
    drawAxes(axes);
    for (const name of ['right', 'up', 'back']) gl.uniform3fv(uniforms[name], axes[name]);
    gl.uniform3fv(uniforms.center, center);
    gl.uniform1f(uniforms.distance, distance);
    gl.uniform1f(uniforms.aspect, width / Math.max(height, 1));
    gl.uniform1f(uniforms.zLow, zLow);
    gl.uniform1f(uniforms.zHigh, zHigh);
    drawBatch(gridBuffer, gl.LINES, 0, gridCount, [.13, .19, .26], false, 1, [0, 0, 0]);
    const size = Number(document.getElementById('point-size').value) * ratio;
    if (document.getElementById('show-map').checked) {
      drawBatch(cloudBuffer, gl.POINTS, 0, mapCount, [0, 0, 0], true, size, origin);
    }
    if (document.getElementById('show-current').checked) {
      drawBatch(cloudBuffer, gl.POINTS, mapCount, currentCount, [.2, 1, 1], false, size + ratio, origin);
    }
    if (document.getElementById('show-path').checked && path.length) {
      // Keep the estimated path visible against wall/floor points.
      gl.disable(gl.DEPTH_TEST);
      const orange = [1, .55, .2];
      drawBatch(pathBuffer, gl.POINTS, 0, path.length / 3, [.25, .15, .12], false, 4 * ratio, [0, 0, 0]);
      drawBatch(pathBuffer, gl.LINE_STRIP, 0, path.length / 3, orange, false, 1, [0, 0, 0]);
      drawBatch(pathBuffer, gl.POINTS, 0, path.length / 3, orange, false, 3 * ratio, [0, 0, 0]);
      drawBatch(pathBuffer, gl.POINTS, 0, 1, [.33, .9, .76], false, 11 * ratio, [0, 0, 0]);
      drawBatch(pathBuffer, gl.POINTS, path.length / 3 - 1, 1, [1, 1, 1], false, 13 * ratio, [0, 0, 0]);
      drawBatch(pathBuffer, gl.POINTS, path.length / 3 - 1, 1, orange, false, 8 * ratio, [0, 0, 0]);
    }
  }

  function requestDraw() {
    if (!pendingDraw) {
      pendingDraw = true;
      requestAnimationFrame(draw);
    }
  }

  function robustBounds() {
    if (fullCoverage && mapCount) {
      const low = [Infinity, Infinity, Infinity], high = [-Infinity, -Infinity, -Infinity];
      for (let i = 0; i < mapCount; i++) {
        for (let axis = 0; axis < 3; axis++) {
          const value = cloudPositions[i * 3 + axis] - origin[axis];
          low[axis] = Math.min(low[axis], value);
          high[axis] = Math.max(high[axis], value);
        }
      }
      return low.map((value, axis) => [value, high[axis]]);
    }
    const axes = [[], [], []];
    const step = Math.max(1, Math.floor(mapCount / 3000));
    for (let i = 0; i < mapCount; i += step) {
      for (let axis = 0; axis < 3; axis++) axes[axis].push(cloudPositions[i * 3 + axis] - origin[axis]);
    }
    if (!axes[0].length) return null;
    axes.forEach(values => values.sort((a, b) => a - b));
    return axes.map(values => [values[Math.floor((values.length - 1) * .02)],
                               values[Math.ceil((values.length - 1) * .98)]]);
  }

  function rebuildGrid() {
    if (!bounds) return;
    const extent = Math.min(30, Math.max(5, ...bounds.slice(0, 2).map(pair => pair[1] - pair[0])));
    const floor = bounds[2][0];
    const vertices = [];
    const minX = Math.floor(center[0] - extent), maxX = Math.ceil(center[0] + extent);
    const minY = Math.floor(center[1] - extent), maxY = Math.ceil(center[1] + extent);
    for (let x = minX; x <= maxX; x++) vertices.push(x, minY, floor, x, maxY, floor);
    for (let y = minY; y <= maxY; y++) vertices.push(minX, y, floor, maxX, y, floor);
    const positions = new Float32Array(vertices);
    gridCount = positions.length / 3;
    upload(gridBuffer, positions);
  }

  function fit() {
    bounds = robustBounds();
    if (!bounds) return;
    center = bounds.map(pair => (pair[0] + pair[1]) / 2);
    const aspect = Math.max(canvas.clientWidth,1) / Math.max(canvas.clientHeight,1);
    const {right,up,back} = basis();
    // Size the view using projected points, including depth, not just the longest world axis.
    distance = 4;
    for (let i=0; i<mapCount*3; i+=3) {
      const x = cloudPositions[i]-origin[0]-center[0];
      const y = cloudPositions[i+1]-origin[1]-center[1];
      const z = cloudPositions[i+2]-origin[2]-center[2];
      const horizontal = Math.abs(x*right[0]+y*right[1])/aspect;
      const vertical = Math.abs(x*up[0]+y*up[1]+z*up[2]);
      const depth = x*back[0]+y*back[1]+z*back[2];
      distance = Math.max(distance,depth+2.41421356*Math.max(horizontal/.86,vertical/.79));
    }
    zLow = bounds[2][0];
    zHigh = bounds[2][1];
    document.getElementById('z-low').textContent = zLow.toFixed(1) + ' m';
    document.getElementById('z-high').textContent = zHigh.toFixed(1) + ' m';
    fitted = true;
    fittedCount = mapCount;
    autoFit = true;
    rebuildGrid();
    requestDraw();
  }

  window.iireCloud = {
    setPath(points) {
      path = new Float32Array(points.flat());
      upload(pathBuffer, path);
      requestDraw();
    }
  };

  function viewMode(top) {
    document.getElementById('iso-cloud').setAttribute('aria-pressed', String(!top));
    document.getElementById('top-cloud').setAttribute('aria-pressed', String(top));
  }
  function zoom(factor) {
    autoFit = false;
    distance = Math.max(.5, Math.min(1000, distance * factor));
    requestDraw();
  }
  const pointers = new Map();
  canvas.addEventListener('pointerdown', event => {
    pointers.set(event.pointerId, event);
    drag = {x: event.clientX, y: event.clientY, pan: event.shiftKey || event.button === 2};
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener('pointermove', event => {
    if (!drag) return;
    if (pointers.size === 2 && pointers.has(event.pointerId)) {
      const span = ([a,b]) => Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY);
      const before = span(pointers.values());
      pointers.set(event.pointerId, event);
      const after = span(pointers.values());
      if (before && after) zoom(before/after);
      return;
    }
    if (!pointers.has(event.pointerId)) return;
    pointers.set(event.pointerId, event);
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    autoFit = false;
    if (drag.pan) {
      const axes = basis(), scale = distance * .828 / Math.max(canvas.clientHeight, 1);
      center = center.map((value, axis) => value - dx * scale * axes.right[axis] + dy * scale * axes.up[axis]);
    } else {
      viewMode(false);
      yaw -= dx * .008;
      pitch = Math.max(-1.5, Math.min(1.55, pitch + dy * .008));
    }
    drag.x = event.clientX;
    drag.y = event.clientY;
    requestDraw();
  });
  for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    canvas.addEventListener(event, e => {
      pointers.delete(e.pointerId);
      const next = pointers.values().next().value;
      drag = next ? {x:next.clientX, y:next.clientY, pan:false} : null;
    });
  }
  canvas.addEventListener('contextmenu', event => event.preventDefault());
  canvas.addEventListener('wheel', event => {
    event.preventDefault();
    zoom(Math.exp(event.deltaY * .001));
  }, {passive: false});
  for (const id of ['show-map', 'show-current', 'show-path', 'point-size']) {
    document.getElementById(id).addEventListener('input', requestDraw);
  }
  document.getElementById('fit-cloud').addEventListener('click', fit);
  document.getElementById('point-size').addEventListener('input', e => {
    e.target.style.setProperty('--progress', (e.target.value-1)*25 + '%');
  });
  document.getElementById('zoom-in').onclick = () => zoom(.8);
  document.getElementById('zoom-out').onclick = () => zoom(1.25);
  document.getElementById('iso-cloud').onclick = () => {
    yaw = -Math.PI / 3;
    pitch = Math.PI / 4;
    viewMode(false);
    fit();
  };
  document.getElementById('top-cloud').addEventListener('click', () => {
    viewMode(true);
    yaw = -Math.PI / 2;
    pitch = Math.PI / 2 - .001;
    fit();
  });
  new ResizeObserver(() => autoFit && fitted ? fit() : requestDraw()).observe(canvas);
  canvas.addEventListener('webglcontextlost', event => {
    event.preventDefault();
    info.textContent = '三维显示连接已中断，请刷新页面恢复；解算不受影响。';
  });

  function cancelPending() {
    generation++;
    if (activeRequest) activeRequest.abort();
    activeRequest = null;
  }

  async function loadSnapshot(status) {
    const key = status.binary_file + ':' + status.revision;
    if (loadedKey === key) return true;
    cancelPending();
    const requestGeneration = generation;
    const controller = new AbortController();
    activeRequest = controller;
    canvas.dataset.loading = 'true';
    try {
      if (status.error) throw new Error(status.error);
      if (!/^(cloud\.bin|history\/cloud_\d{8}\.bin)$/.test(status.binary_file)) throw new Error('点云文件名无效');
      const binary = await fetch(status.binary_file + '?revision=' + status.revision,
                                 {cache: 'no-store', signal: controller.signal});
      if (!binary.ok) throw new Error('所选点云暂不可用，请重新选择时间');
      const data = await binary.arrayBuffer();
      if (requestGeneration !== generation) return false;
      if (data.byteLength < 16) throw new Error('点云数据头无效');
      const header = new DataView(data);
      if (header.getUint32(0, true) !== 0x31434949) throw new Error('点云数据头无效');
      if (header.getUint32(4, true) !== status.revision) return false;
      const maps = header.getUint32(8, true), frames = header.getUint32(12, true);
      if (maps > 2147483647 || frames > 6000 || data.byteLength !== 16 + (maps + frames) * 12) {
        throw new Error('点云数据长度无效');
      }
      cloudPositions = new Float32Array(data, 16);
      mapCount = maps;
      currentCount = frames;
      origin = status.origin;
      revision = status.revision;
      loadedKey = key;
      upload(cloudBuffer, cloudPositions);
      canvas.dataset.revision = revision;
      canvas.dataset.mapPoints = mapCount;
      canvas.dataset.currentPoints = currentCount;
      canvas.dataset.snapshotFile = status.binary_file;
      const full = status.map_mode === 'full';
      fullCoverage = full;
      document.getElementById('map-mode-label').textContent = full ? '累计点云' : '滚动点云';
      document.getElementById('map-policy').textContent = full ?
        '全程累计保留此前所有已观测体素，10 cm 合并重复空间点，不淘汰旧区域。' :
        '滚动地图：10 cm 体素，最多 8 万点，会淘汰最久未更新的区域。';
      canvas.dataset.mapMode = full ? 'full' : 'rolling';
      info.textContent = '';
      document.getElementById('cloud-count').textContent = mapCount.toLocaleString() + ' 点';
      document.getElementById('frame-info').textContent = '当前帧 ' + currentCount.toLocaleString() + ' 点';
      if (!fitted || (autoFit && mapCount > fittedCount * 1.4)) fit();
      else requestDraw();
      return true;
    } catch (error) {
      if (error.name !== 'AbortError' && requestGeneration === generation) info.textContent = '点云显示：' + window.viewerMessage(error.message);
      return false;
    } finally {
      if (requestGeneration === generation) canvas.dataset.loading = 'false';
    }
  }
  window.iireCloud.loadSnapshot = loadSnapshot;
  window.iireCloud.cancelPending = cancelPending;

  async function refreshCloud() {
    if (fetching || window.iireTimeline) return;
    fetching = true;
    try {
      const response = await fetch('cloud_status.json', {cache: 'no-store'});
      if (response.ok) await loadSnapshot(await response.json());
    } finally {
      fetching = false;
    }
  }
  requestDraw();
  setTimeout(refreshCloud, 0);
  setInterval(refreshCloud, 1000);
})();
