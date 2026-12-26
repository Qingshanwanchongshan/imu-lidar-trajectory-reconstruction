/* Synchronize the historical cloud, trajectory and position without pausing acquisition. */
(() => {
  'use strict';
  const {TimelineState, prefixAtTime} = window.IireTimelineState;
  const state = new TimelineState();
  const slider = document.getElementById('timeline');
  const label = document.getElementById('time-label');
  const mode = document.getElementById('time-mode');
  const info = document.getElementById('timeline-info');
  const playButton = document.getElementById('time-play');
  const latestButton = document.getElementById('time-latest');
  let latestStatus = null, history = null, fetching = false;
  let requestedKey = '', cloudTimer = null, playTimer = null, playing = false;

  function timeLabel(seconds) {
    const tenths = Math.max(0, Math.round(seconds * 10)), whole = Math.floor(tenths / 10);
    return `${String(Math.floor(whole / 60)).padStart(2, '0')}:${String(whole % 60).padStart(2, '0')}.${tenths % 10}`;
  }

  function stopPlayback() {
    playing = false;
    clearTimeout(playTimer);
    playButton.querySelector('use').setAttribute('href', '#play');
    playButton.title = '播放';
    playButton.setAttribute('aria-label', playButton.title);
  }

  function show(delay = 0) {
    const selected = state.selected;
    slider.disabled = !selected;
    slider.max = String(Math.max(state.entries.length - 1, 0));
    slider.value = String(Math.max(state.index, 0));
    slider.dataset.follow = String(state.follow);
    slider.dataset.selectedId = selected ? String(selected.id) : '';
    slider.dataset.selectedTime = selected ? String(selected.t_s) : '';
    playButton.disabled = state.entries.length < 2;
    const running = latestStatus && ['starting', 'running', 'draining'].includes(latestStatus.state);
    mode.textContent = running ? '跟随最新' : '跳至末尾';
    latestButton.title = mode.textContent;
    latestButton.setAttribute('aria-label', mode.textContent);
    latestButton.disabled = !selected || state.follow;
    slider.style.setProperty('--progress', (100 * slider.value / (Number(slider.max) || 1)) + '%');
    if (selected) {
      label.textContent = timeLabel(selected.t_s);
      slider.setAttribute('aria-valuetext',label.textContent);
      document.getElementById('time-total').textContent = timeLabel(state.entries.at(-1).t_s);
      info.textContent = `${state.entries.length} 个历史快照 · 可回看 ${timeLabel(state.entries[0].t_s)}–${timeLabel(state.entries.at(-1).t_s)}` +
                         (history.truncated ? ` · 保留最近 ${history.retained_limit} 个快照` : '') + ' · 拖动后点云、轨迹和位置同步变化';
    }
    if (latestStatus && window.iireRenderPath) {
      const points = latestStatus.path_xyz || [], times = latestStatus.path_t_s || [];
      const visible = selected && times.length === points.length ? prefixAtTime(points, times, selected.t_s) :
                      state.follow ? points : [];
      window.iireRenderPath(visible, times, latestStatus.last_stamp_ns);
      slider.dataset.visiblePoses = String(visible.length);
    }
    if (!selected || !window.iireCloud || !history) return;
    const key = selected.binary_file + ':' + selected.id;
    if (key === requestedKey) return;
    requestedKey = key;
    clearTimeout(cloudTimer);
    window.iireCloud.cancelPending();
    const snapshot = {...selected, origin: history.origin, revision: selected.id, error: null};
    cloudTimer = setTimeout(async () => {
      if (state.selected?.id !== snapshot.id) return;
      const loaded = await window.iireCloud.loadSnapshot(snapshot);
      if (!loaded && requestedKey === key) requestedKey = '';
    }, delay);
  }

  slider.addEventListener('input', () => {
    stopPlayback();
    state.selectIndex(Number(slider.value));
    show(80);
  });
  latestButton.addEventListener('click', () => {
    stopPlayback();
    state.goLive();
    show();
  });
  playButton.addEventListener('click', () => {
    if (playing) {
      stopPlayback();
      show();
      return;
    }
    if (state.entries.length < 2) return;
    if (state.index >= state.entries.length - 1) state.selectIndex(0);
    else state.selectIndex(state.index);
    playing = true;
    playButton.querySelector('use').setAttribute('href', '#pause');
    playButton.title = '暂停';
    playButton.setAttribute('aria-label', playButton.title);
    show();
    function advance() {
      if (!playing) return;
      if (state.index >= state.entries.length - 1) {
        stopPlayback();
        show();
        return;
      }
      const delay = Math.max(100, Math.min(2000,
        (state.entries[state.index + 1].t_s - state.selected.t_s) * 1000));
      playTimer = setTimeout(() => {
        state.step();
        show();
        advance();
      }, delay);
    }
    advance();
  });

  window.iireTimeline = {
    updateStatus(status) {
      latestStatus = status;
      show();
    }
  };

  async function refreshHistory() {
    if (fetching) return;
    fetching = true;
    try {
      const response = await fetch('history.json', {cache: 'no-store'});
      if (response.ok) {
        const next = await response.json();
        if (next.version !== 1 || !Array.isArray(next.origin) || next.origin.length !== 3) {
          throw new Error('历史数据格式无效');
        }
        state.update(next.entries);
        history = next;
        show();
      } else if (!history && window.iireCloud) {
        // Existing results recorded before history support still display their latest cloud.
        const latest = await fetch('cloud_status.json', {cache: 'no-store'});
        if (latest.ok) await window.iireCloud.loadSnapshot(await latest.json());
        if (latestStatus && ['complete', 'stopped'].includes(latestStatus.state)) {
          label.textContent = '无历史';
          info.textContent = '新运行会自动保存历史；此旧结果可以查看最后一帧和最终累积点云。';
        }
      }
    } catch (error) {
      info.textContent = '时间轴：' + window.viewerMessage(error.message);
    } finally {
      fetching = false;
    }
  }
  refreshHistory();
  setInterval(refreshHistory, 1000);
})();
