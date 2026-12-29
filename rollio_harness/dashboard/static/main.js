import { createTwin } from './scene.js';
import { installVoice } from './voice.js';

const $ = (s) => document.querySelector(s),
  all = (s) => [...document.querySelectorAll(s)];
const press = (el, v) => el.setAttribute('aria-pressed', String(v));
const icon = (name) => '<i data-lucide="' + name + '"></i>';
const icons = () => window.lucide.createIcons();
const pad = (n) => String(n).padStart(2, '0');
const fmt = (t) =>
  pad(Math.floor(t / 60)) + ':' + pad(Math.floor(t % 60)) + '.' + pad(Math.floor(t * 100) % 100);
const number = (n) => Number(n).toFixed(1);
const names = ['全局视角', '左腕视角', '右腕视角'];
const descriptions = {
  left_open: '左爪升至 85 mm',
  left_close: '左爪低于 85 mm',
  right_open: '右爪升至 85 mm',
  right_close: '右爪低于 85 mm',
};
const armColor = (i) => (i ? 'var(--b)' : 'var(--a)');
let timer;
function toast(s) {
  clearTimeout(timer);
  $('#toast').textContent = s;
  $('#toast').hidden = false;
  timer = setTimeout(() => ($('#toast').hidden = true), 3400);
}
function note(message) {
  $('#notice').textContent = message;
  $('#notice').hidden = !message;
}
async function init() {
  const data = await (await fetch('/api/data')).json();
  const cfg = data.config,
    rec = data.episode;
  const states = rec?.states || [],
    end = states.length - 1,
    fps = rec?.fps || 30;
  let frame = Math.min(end, Math.round(fps * 30)),
    playing = false,
    anchor = 0,
    ts = 0,
    speed = 1;
  let current = null,
    observation = false,
    trail = true,
    enlarged = -1,
    tab = 0,
    selected = 0,
    twin = null;
  const markers = Object.keys(rec?.edges || {}).map(Number);
  const summary = () => {
    if (tab === 2) return '离线演练。实机执行未开放，倒水任务尚未接入。';
    if (tab === 1) {
      const r = data.runs[selected];
      return !r
        ? '暂无倒水日志。'
        : r.exited
          ? '本次运行经过' + r.elapsed + '秒离开零位。'
          : '观察了' + r.elapsed + '秒，双臂仍在零位附近。';
    }
    if (!current) return '暂无有效反馈。';
    return (
      (observation ? '现场只读观测。' : '示教回放，第' + Math.floor(frame / fps) + '秒。') +
      '左爪开度' +
      number(current[6] * 1000) +
      '毫米，右爪开度' +
      number(current[13] * 1000) +
      '毫米。'
    );
  };
  $('#loading').hidden = true;
  $('[data-page="0"]').hidden = false;
  $('#name').textContent = rec?.name === '书本和杯子归位' ? '书本与杯子归位' : '双臂数字孪生';
  $('#source').textContent = rec
    ? rec.name +
      ' · EP ' +
      String(rec.index).padStart(3, '0') +
      ' · ' +
      fps +
      ' Hz · 三路视频按相对时间同步'
    : '未载入示教';
  $('#live').disabled = !data.observe;
  $('#live').title = data.observe ? '订阅已在启动时开启' : '需使用 --observe 启动控制台';
  $('#record').disabled = !rec;
  $('#cams').innerHTML = names
    .map(
      (n, i) =>
        '<button class="cam" aria-label="' +
        n +
        '"><video muted playsinline preload="auto"></video><img hidden alt="' +
        n +
        '"><em hidden></em><span class="row"><span class="mono">0' +
        (i + 1) +
        '</span>' +
        n +
        '<span class="spacer"></span>' +
        icon('expand') +
        '</span></button>',
    )
    .join('');
  const cams = all('.cam'),
    videos = all('.cam video'),
    photos = all('.cam img');
  const videoErrors = new Set();
  cams.forEach((c, i) => {
    c.onclick = () => zoom(i === enlarged ? -1 : i);
    if (rec?.cameras[i]) {
      const v = videos[i];
      v.src = '/video/' + i;
      v.onloadedmetadata = () => sync(true);
      v.onerror = () => {
        videoErrors.add(i);
        sync();
      };
    }
  });
  $('#gauges').innerHTML = ['左爪', '右爪']
    .map(
      (label, i) =>
        '<div class="gauge" style="--side:' +
        armColor(i) +
        '">' +
        label +
        '<div><b>—</b>mm</div><i><u></u></i></div>',
    )
    .join('');
  $('#joints').innerHTML = Array.from(
    { length: 18 },
    (_, i) => '<span>' + (i < 6 ? 'J' + (i + 1) : '—') + '</span>',
  ).join('');
  const feedback = all('#joints span').slice(6),
    gauges = all('.gauge b'),
    meters = all('.gauge u');
  function show(row) {
    current = row;
    if (row) twin?.set(row);
    $('#twin').style.visibility = row ? 'visible' : 'hidden';
    feedback.forEach(
      (s, i) =>
        (s.textContent = row ? Math.round((row[i + (i >= 6 ? 1 : 0)] * 180) / Math.PI) + '°' : '—'),
    );
    gauges.forEach((s, i) => {
      const mm = row ? row[i * 7 + 6] * 1000 : 0;
      s.textContent = row ? number(mm) : '—';
      meters[i].style.width = Math.min(mm, 100) + '%';
    });
  }
  try {
    twin = createTwin($('#twin'), data.joints, states);
  } catch (e) {
    console.error(e);
    note('无法初始化 WebGL 2，请启用浏览器图形加速。仍可查看相机与反馈。');
  }
  function zoom(i) {
    if (enlarged >= 0) {
      const old = observation ? photos[enlarged] : videos[enlarged];
      old.classList.remove('zoom');
      old.onclick = null;
      cams[enlarged].prepend(old);
      const clone = cams[enlarged].querySelector('canvas');
      clone?.remove();
    }
    enlarged = i;
    cams.forEach((c, j) => press(c, j === i));
    if (i >= 0) {
      const el = observation ? photos[i] : videos[i];
      const thumb = document.createElement('canvas');
      thumb.width = 320;
      thumb.height = 240;
      thumb.style = 'width:100%;height:100%;object-fit:cover';
      cams[i].prepend(thumb);
      el.classList.add('zoom');
      $('#stage').append(el);
      el.onclick = () => zoom(-1);
      // Moving a playing video between parents can pause it.
      if (playing && !observation) el.play().catch(() => {});
      updateThumb();
    }
    $('#viewName').textContent = i < 0 ? '3D 数字孪生' : names[i];
    $('#views').hidden = i >= 0;
    $('#trail').hidden = i >= 0 || observation;
    $('#home').title = i >= 0 ? '返回 3D' : '恢复视角';
    $('#home').setAttribute('aria-label', $('#home').title);
    $('#stageNote').textContent = i < 0 ? '拖动旋转 · 滚轮缩放' : '点击画面返回 3D';
    if (i >= 0) note(cams[i].querySelector('em').textContent);
    else if (twin) note(observation && !current ? '无有效现场反馈' : '');
    else note('无法初始化 WebGL 2，请启用浏览器图形加速。');
  }
  function updateThumb() {
    if (enlarged < 0) return;
    const media = observation ? photos[enlarged] : videos[enlarged];
    const canvas = cams[enlarged].querySelector('canvas');
    if (observation ? media.naturalWidth : media.readyState >= 2)
      canvas.getContext('2d').drawImage(media, 0, 0, 320, 240);
  }
  function label(i, s) {
    const el = cams[i].querySelector('em');
    el.hidden = !s;
    el.textContent = s;
    if (enlarged === i) note(s);
  }
  function sync(force = false) {
    if (!rec || observation) return;
    videos.forEach((v, i) => {
      const info = rec.cameras[i];
      if (!info || videoErrors.has(i)) {
        label(i, '视频不可用');
        return;
      }
      const time = frame / fps;
      const missing = frame >= info.frames || (Number.isFinite(v.duration) && time >= v.duration);
      label(i, missing ? '末尾缺帧' : '');
      if (v.readyState < 1) return;
      const t = Math.min(time, Math.max(0, v.duration - 1 / info.fps));
      if (force || Math.abs(v.currentTime - t) > 0.085) v.currentTime = t;
      if (playing && !missing && v.paused) v.play().catch(() => {});
      if (!playing || missing) v.pause();
    });
    updateThumb();
  }
  videos.forEach((v) => (v.onseeked = updateThumb));
  $('#time').max = Math.max(0, end);
  for (const n of markers) {
    const tick = document.createElement('b');
    tick.style.left = (n / end) * 100 + '%';
    tick.style.setProperty('--arm', armColor(rec.edges[n][0].startsWith('right')));
    $('#track').prepend(tick);
  }
  function render(i, seek = false) {
    if (!rec || observation) return;
    frame = Math.max(0, Math.min(i, end));
    show(states[frame]);
    $('#time').value = frame;
    $('#track').style.setProperty('--pct', (frame / Math.max(1, end)) * 100 + '%');
    $('#clock').textContent = fmt(frame / fps) + ' / ' + fmt(end / fps);
    $('#frame').textContent = 'FRAME ' + String(frame).padStart(4, '0') + ' / ' + end;
    const n = markers.findLast((v) => v <= frame);
    $('#moment').textContent =
      n === undefined ? '示教起点' : '最近事件 · ' + rec.edges[n].map((e) => descriptions[e]).join(' / ');
    sync(seek);
  }
  let playbackFrame = 0;
  function loop(now) {
    if (!playing) return;
    const n = Math.min(end, anchor + Math.floor(((now - ts) * fps * speed) / 1000));
    if (n !== frame) render(n);
    if (n >= end) play(false);
    else playbackFrame = requestAnimationFrame(loop);
  }
  function play(on) {
    if (!rec || observation || playing === on) return;
    playing = on;
    $('#play').innerHTML = icon(on ? 'pause' : 'play');
    $('#play').setAttribute('aria-label', on ? '暂停' : '播放');
    icons();
    if (on) {
      if (frame === end) render(0, true);
      anchor = frame;
      ts = performance.now();
      sync(true);
      playbackFrame = requestAnimationFrame(loop);
    } else {
      cancelAnimationFrame(playbackFrame);
      sync(true);
    }
  }
  $('#play').onclick = () => play(!playing);
  $('#time').oninput = (e) => {
    play(false);
    render(+e.target.value, true);
  };
  $('#rate').onchange = (e) => {
    speed = +e.target.value;
    anchor = frame;
    ts = performance.now();
    videos.forEach((v) => (v.playbackRate = speed));
  };
  $('#next').onclick = () => {
    play(false);
    render(markers.find((n) => n > frame) ?? end, true);
  };
  $('#prev').onclick = () => {
    play(false);
    render(markers.findLast((n) => n < frame) ?? 0, true);
  };
  const toggleTrail = (v) => {
    trail = v;
    press($('#trail'), v);
    twin?.trails(v && !observation);
  };
  $('#trail').onclick = () => toggleTrail(!trail);
  function view(key) {
    zoom(-1);
    twin?.view(key);
  }
  $('#home').onclick = () => view('home');
  all('[data-view]').forEach((b) => (b.onclick = () => view(b.dataset.view)));
  $('#enlarge').onclick = async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await $('#stage').requestFullscreen();
    } catch {
      toast('浏览器未允许全屏');
    }
  };
  const phases = [
    ['场景预检', '模拟', '演练输入为待归位。真实场景需要图像证据，证据不足时转人工复核。'],
    ['书杯归位', '模拟调用', '演练调用书杯工具。此处回放的是示教记录，未向机器人发送动作。'],
    [
      '稳定复核',
      '模拟通过',
      '演练使用模拟时钟和判断。实际需至少相隔 ' + cfg.stable + ' 秒的两次独立观测一致。',
    ],
    ['人工交接', '模拟确认', '演练使用模拟人工确认。真实交接需确认空载且双爪开度均达到 85 mm。'],
    ['倒水任务', '未接入', '倒水工具尚未通过验收，编排在此阻断。控制台不执行实机任务。'],
  ];
  const rehearsed = data.simulate.calls.includes('pour_water_into_cup');
  $('#steps').innerHTML = phases
    .map(
      ([name, status], i) =>
        '<button class="step"><b>' +
        (i === 4 ? icon('lock') : pad(i + 1)) +
        '</b>' +
        name +
        '<small>' +
        (rehearsed ? status : '未确认') +
        '</small></button>',
    )
    .join('');
  all('.step').forEach(
    (b, i) =>
      (b.onclick = () => {
        all('.step').forEach((el, j) => press(el, j === i));
        $('#detail').textContent = rehearsed ? phases[i][2] : '演练中断，详见接入检查。';
      }),
  );
  all('.step')[1].click();
  const checks = [
    [
      'H50 书杯归位',
      cfg.step == null ? '待选择权重' : '已配置',
      '控制分支和训练期 RTC 分支由 Harness 独立选择。可用模式为 ' + cfg.modes.join('、') + '。',
      cfg.selected + (cfg.step != null ? ' / ' + cfg.step : ''),
    ],
    [
      'Valen 视觉复核',
      cfg.calibration === 'calibrated' ? '已配置标定' : '待标定',
      '检查书、杯、双爪清空状态和位置关系。最小复核间隔 ' + cfg.stable + ' 秒。当前没有在线评估。',
      cfg.model,
    ],
    [
      '任务交接',
      '需人工确认',
      '开度达到 85 mm 仍需确认双爪空载。自主交接已锁定。',
      'allow_auto_commit = ' + cfg.auto,
    ],
    [
      '倒水任务',
      cfg.pour ? '待验收' : '工具禁用',
      '训练实验与 Harness 接入独立管理。倒水策略、交接位姿和复核条件需分别验收。',
      'pour_water_into_cup',
    ],
    [
      '编排演练',
      '模拟结果',
      '启动时通过临时场景运行 prepare。结果不写入日常场景。',
      data.simulate.status,
    ],
    [
      '语音助手',
      data.asr ? '本地识别' : '仅文字输入',
      '仅支持切换视图、控制回放及查询状态。录音在本机内存中处理。',
      [data.asr ? 'Vosk' : '识别模型未载入', data.tts ? 'Piper TTS' : '合成模型未载入'].join(' / '),
    ],
  ];
  for (const [name, status, copy, code] of checks) {
    const el = document.createElement('article');
    el.className = 'panel pad';
    el.innerHTML =
      '<div class="row"><h2></h2><span class="spacer"></span><span class="chip"></span></div><p></p><div class="mono"></div>';
    ['h2', '.chip', 'p', '.mono'].forEach(
      (s, i) => (el.querySelector(s).textContent = [name, status, copy, code][i]),
    );
    $('#checks').append(el);
  }
  const selectRun = (i) => {
    selected = i;
    all('.run').forEach((b, j) => press(b, i === j));
    const r = data.runs[i];
    if (!r) return;
    $('#report').innerHTML =
      '<h2>指令与实测关节偏移</h2><p>相对零位的最大绝对关节角 · rad</p><canvas aria-label="关节角曲线"></canvas><div class="row"><span style="color:var(--a)">━ 实测</span><span style="color:var(--b)">━ 指令</span><span class="spacer"></span><span class="small">起步阈值 0.05 rad</span></div><div class="stats"></div><h2>零位期间的夹爪反馈</h2><p class="widths"></p><span class="chip"></span>';
    $('#report .stats').innerHTML =
      '<div>' +
      (r.exited ? '离开耗时' : '观察时长') +
      '<b>' +
      r.elapsed.toFixed(2) +
      ' s</b></div><div>收到动作块<b>' +
      r.chunks +
      '</b></div>';
    $('.widths').textContent =
      '起始 → 最小值（mm）　左 ' +
      r.initial[0] +
      ' → ' +
      r.minimum[0] +
      '　右 ' +
      r.initial[1] +
      ' → ' +
      r.minimum[1];
    const flag = Math.min(...r.minimum) < 80;
    $('#report .chip').textContent = flag ? '注意 · 零位附近爪宽低于 80 mm' : '双爪开度均在 80 mm 以上';
    $('#report .chip').classList.toggle('orange', flag);
    chart(r);
  };
  const maxTime = Math.max(...data.runs.map((r) => r.elapsed), 0.01);
  if (!data.runs.length) $('#history').textContent = '暂无可用日志';
  data.runs.forEach((r, i) => {
    const b = document.createElement('button');
    b.className = 'run';
    b.innerHTML = '<span></span><span></span><i><u></u></i><b></b>';
    const parts = r.name.split('_');
    b.children[0].textContent =
      parts[1].slice(4, 6) +
      '/' +
      parts[1].slice(6) +
      ' ' +
      parts[2].slice(0, 2) +
      ':' +
      parts[2].slice(2, 4) +
      ':' +
      parts[2].slice(4);
    b.children[1].textContent = (r.checkpoint ?? '—') + ' ' + (r.name.endsWith('rtc') ? 'RTC' : '同步');
    b.children[2].style.color = b.children[3].style.color = r.exited ? 'var(--a)' : 'var(--warn)';
    b.querySelector('u').style.width = (r.elapsed / maxTime) * 100 + '%';
    b.lastChild.textContent = (r.exited ? '' : '≥') + r.elapsed.toFixed(2) + ' s';
    b.onclick = () => selectRun(i);
    $('#history').append(b);
  });
  window.addEventListener('resize', () => {
    if (tab === 1 && data.runs[selected]) chart(data.runs[selected]);
  });
  async function review() {
    $('#refresh').disabled = true;
    $('#audit').textContent = '';
    $('#barrier').textContent = '正在读取本地复核记录…';
    try {
      const response = await fetch('/api/review', { signal: AbortSignal.timeout(3000) });
      if (!response.ok) throw Error();
      const { last, barrier, marker, unreadable } = await response.json();
      $('#barrier').textContent =
        [
          marker ? '存在运行标记，可能正在运行或曾被中断' : '',
          barrier ? '场景阻断 · ' + barrier : '',
          unreadable ? '记录不完整，请人工核查' : '',
        ]
          .filter(Boolean)
          .join(' / ') || '未发现阻断记录，不代表已通过验收。';
      $('#audit').textContent = last
        ? [new Date(last.ts * 1000).toLocaleString(), last.phase, last.verdict, last.reason].join(' · ')
        : '暂无可用的视觉审计记录';
    } catch {
      $('#barrier').textContent = '无法读取场景状态，需人工核查。';
    } finally {
      $('#refresh').disabled = false;
    }
  }
  $('#refresh').onclick = review;
  function page(i) {
    tab = i;
    if (i !== 0) play(false);
    all('[data-tab]').forEach((b, j) => press(b, j === i));
    all('[data-page]').forEach((el, j) => (el.hidden = i !== j));
    if (i === 1) selectRun(selected);
    if (i === 2) review();
  }
  all('[data-tab]').forEach((b, i) => (b.onclick = () => page(i)));
  let generation = 0,
    expire;
  function stale() {
    show(null);
    $('#frame').textContent = 'NO DATA';
    note('现场反馈已失效，等待新帧');
    photos.forEach((el, i) => {
      el.hidden = true;
      label(i, '无有效帧');
    });
    $('#cams canvas')?.getContext('2d').clearRect(0, 0, 320, 240);
  }
  async function poll(id) {
    if (!observation || id !== generation) return;
    try {
      const res = await fetch('/api/snapshot', { signal: AbortSignal.timeout(5500) });
      if (!res.ok) throw Error();
      const obs = await res.json();
      if (id !== generation) return;
      const remain = 250 - (Date.now() - obs.ts * 1000);
      if (remain <= 0 || remain > 250) throw Error();
      clearTimeout(expire);
      expire = setTimeout(stale, remain);
      photos.forEach((el, i) => {
        el.src = 'data:image/jpeg;base64,' + obs.images[i];
        el.hidden = false;
        label(i, '');
      });
      show(obs.state);
      updateThumb();
      note(!twin && enlarged < 0 ? 'WebGL 2 不可用，可查看相机与关节反馈' : '');
      $('#frame').textContent = new Date(obs.ts * 1000).toLocaleTimeString();
    } catch {
      if (id === generation) stale();
    }
    if (id === generation) setTimeout(() => poll(id), current ? 60 : 800);
  }
  function source(live) {
    play(false);
    zoom(-1);
    observation = live;
    generation++;
    clearTimeout(expire);
    $('#record').disabled = !rec;
    press($('#record'), !live && !!rec);
    press($('#live'), live);
    $('.transport').hidden = live || !rec;
    $('#feedback').textContent = live ? '现场只读' : rec ? '示教记录' : '无数据';
    $('#badge').textContent = live ? '现场观测' : rec ? '离线回放' : '无记录';
    $('#name').textContent = live
      ? 'PiPER 现场观测'
      : rec?.name === '书本和杯子归位'
        ? '书本与杯子归位'
        : '双臂数字孪生';
    $('#source').hidden = live;
    $('#trail').hidden = live;
    toggleTrail(trail);
    videos.forEach((v, i) => {
      v.hidden = live;
      photos[i].hidden = !live;
      label(i, '');
    });
    if (live) {
      stale();
      poll(generation);
    } else if (rec) render(frame, true);
    else {
      show(null);
      cams.forEach((b) => (b.disabled = true));
      note('未找到示教数据，请使用 --dataset 指定 LeRobot 目录');
    }
  }
  $('#live').onclick = () => source(true);
  $('#record').onclick = () => source(false);
  source(!rec && data.observe);
  document.addEventListener('keydown', (e) => {
    if ($('#voice').open || e.target.closest('input,button,select')) return;
    if (e.code === 'Space' && tab === 0) {
      e.preventDefault();
      play(!playing);
    }
    if (e.key === 'Escape') zoom(-1);
  });
  installVoice(data, {
    summary,
    page,
    zoom,
    view,
    skip: (prev) => {
      if (observation || !rec) return '请先切换到示教回放';
      page(0);
      $(prev ? '#prev' : '#next').click();
    },
    toggleTrail: (on) => {
      if (observation || !rec) return '末端轨迹仅在示教回放中可用';
      toggleTrail(on);
    },
    toast,
    play: (on) => {
      if (observation || !rec) return '请先切换到示教回放';
      page(0);
      play(on);
      return on ? '开始播放示教' : '已暂停回放';
    },
  });
  icons();
}
function chart(r) {
  const c = $('#report canvas'),
    w = c.clientWidth,
    h = 193;
  c.width = w * 2;
  c.height = h * 2;
  const ctx = c.getContext('2d');
  ctx.scale(2, 2);
  const yMax = Math.max(0.06, ...r.trace.map((x) => Math.max(x[1], x[2]))) * 1.1;
  const y = (x) => h - 25 - (x / yMax) * (h - 35);
  ctx.font = '12px monospace';
  ctx.fillStyle = '#98acbf';
  for (let i = 0; i <= 5; i++) {
    const x = 38 + (i * (w - 80)) / 5;
    ctx.fillText(((i * r.elapsed) / 5).toFixed(1) + 's', x - 10, h - 4);
    ctx.strokeStyle = '#26374b';
    ctx.beginPath();
    ctx.moveTo(x, 5);
    ctx.lineTo(x, h - 25);
    ctx.stroke();
  }
  for (const a of [0, 0.025, 0.05]) {
    ctx.fillText(String(a), 0, y(a) + 4);
    ctx.strokeStyle = a === 0.05 ? '#dfaa60' : '#26374b';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(38, y(a));
    ctx.lineTo(w - 30, y(a));
    ctx.stroke();
  }
  ctx.setLineDash([]);
  ctx.lineWidth = 1.8;
  for (const j of [2, 1]) {
    ctx.beginPath();
    ctx.strokeStyle = j === 1 ? '#54f3d2' : '#b399ff';
    for (const row of r.trace)
      ctx.lineTo(38 + (row[0] / Math.max(0.001, r.trace.at(-1)[0])) * (w - 80), y(row[j]));
    ctx.stroke();
  }
}
init().catch((e) => {
  console.error(e);
  $('#loading').hidden = false;
  $('#loading').textContent = '控制台加载失败，请检查服务日志。';
});
