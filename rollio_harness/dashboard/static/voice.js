const $ = (s) => document.querySelector(s);
export function installVoice(data, ui) {
  const dialog = $('#voice'),
    listen = $('#listen'),
    status = $('#speechStatus');
  let stop = null,
    token = 0,
    sound = null,
    context = null;
  const commands = new Map();
  function register(labels, action) {
    for (const phrase of labels.split(' ')) commands.set(phrase, action);
  }
  const speakable = () =>
    data.tts ||
    window.speechSynthesis?.getVoices().some((v) => v.localService && v.lang.startsWith('zh'));
  function silent() {
    token++;
    sound?.stop();
    sound = null;
    window.speechSynthesis?.cancel();
  }
  function enableAudio() {
    if (!window.AudioContext) return;
    context ??= new AudioContext();
    context.resume().catch(() => {});
  }
  async function speak(text) {
    silent();
    const id = token;
    if (!speakable()) {
      ui.toast(text);
      status.textContent = text;
      return;
    }
    if (!data.tts) {
      const msg = new SpeechSynthesisUtterance(text);
      msg.voice = speechSynthesis.getVoices().find((v) => v.localService && v.lang.startsWith('zh'));
      speechSynthesis.speak(msg);
      return;
    }
    try {
      const res = await fetch('/api/speak', { method: 'POST', body: text });
      if (!res.ok) throw Error();
      const buffer = await context.decodeAudioData(await res.arrayBuffer());
      if (id !== token) return;
      sound = context.createBufferSource();
      sound.buffer = buffer;
      sound.connect(context.destination);
      sound.start();
    } catch {
      status.textContent = text;
      ui.toast('播报不可用 · ' + text);
    }
  }
  register('报告状态 汇报状态 查询状态 当前状态', () => ui.summary());
  register('播放回放 开始播放 继续播放 播放', () => ui.play(true));
  register('暂停播放 暂停回放 暂停 停止播放', () => ui.play(false));
  register('打开起步诊断 起步诊断', () => ui.page(1));
  register('接入检查 打开接入检查', () => ui.page(2));
  register('返回指挥台 任务指挥台', () => ui.page(0));
  register('返回三维 三维模型 视角复位', () => {
    ui.page(0);
    ui.view('home');
  });
  register('俯视 正面', (s) => {
    ui.page(0);
    ui.view(s === '俯视' ? 'top' : 'front');
  });
  register('全局视角 左腕视角 右腕视角 左手视角 右手视角 左相机 右相机', (s) => {
    ui.page(0);
    ui.zoom(s.startsWith('左') ? 1 : s.startsWith('右') ? 2 : 0);
  });
  register('显示轨迹 隐藏轨迹', (s) => {
    ui.page(0);
    ui.zoom(-1);
    return ui.toggleTrail(s === '显示轨迹');
  });
  register('上一个事件 下一个事件', (s) => ui.skip(s.startsWith('上')));
  register('语音帮助', () => '可以说，开始播放，暂停回放，打开起步诊断，或者，报告状态。');
  function run(raw) {
    const text = raw.replace(/[，。！？\s]/g, '');
    const command = commands.get(text);
    if (!command) {
      status.textContent = text ? '只支持界面指令，请试试下方示例' : '没听清，请重试';
      return;
    }
    const result = command(text) || text;
    dialog.close();
    ui.toast(result);
    speak(result);
  }
  function release() {
    if (stop) stop(true);
    status.textContent = data.asr ? '点击麦克风说话' : '本地语音识别未载入，可输入文字';
  }
  $('#mic').onclick = () => {
    enableAudio();
    release();
    dialog.showModal();
  };
  $('#closeVoice').onclick = () => dialog.close();
  dialog.addEventListener('close', release);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && dialog.open) dialog.close();
  });
  $('#silent').onclick = silent;
  for (const b of [$('#read'), $('#speak')])
    b.onclick = () => {
      if (stop) stop(true);
      enableAudio();
      const text = ui.summary();
      status.textContent = text;
      ui.toast(text);
      speak(text);
    };
  $('#voiceForm').onsubmit = (e) => {
    e.preventDefault();
    enableAudio();
    const v = $('#typed').value;
    $('#typed').value = '';
    run(v);
  };
  for (const phrase of [
    '开始播放',
    '暂停回放',
    '全局视角',
    '左腕视角',
    '右腕视角',
    '返回三维',
    '显示轨迹',
    '隐藏轨迹',
    '打开起步诊断',
    '接入检查',
    '返回指挥台',
    '报告状态',
  ]) {
    const b = document.createElement('button');
    b.textContent = phrase;
    b.onclick = () => {
      enableAudio();
      run(phrase);
    };
    $('.examples').append(b);
  }
  listen.disabled = !data.asr || !navigator.mediaDevices?.getUserMedia || !window.AudioWorkletNode;
  if (listen.disabled) $('#speechHint').textContent = '识别不可用，可用文字或快捷指令';
  let attempt = 0;
  dialog.addEventListener('close', () => attempt++);
  listen.onclick = async () => {
    if (stop) {
      stop(false);
      return;
    }
    const id = ++attempt;
    silent();
    enableAudio();
    listen.disabled = true;
    status.textContent = '正在请求麦克风…';
    let stream, recorder, timer;
    const cleanup = () => {
      clearTimeout(timer);
      stream?.getTracks().forEach((t) => t.stop());
      recorder?.close().catch(() => {});
      listen.classList.remove('recording');
      stop = null;
    };
    try {
      stream = await navigator.mediaDevices.getUserMedia({
        audio: { channelCount: 1, echoCancellation: true },
        video: false,
      });
      if (id !== attempt) {
        cleanup();
        listen.disabled = false;
        return;
      }
      recorder = new AudioContext({ sampleRate: 16000 });
      await recorder.audioWorklet.addModule('/pcm.js');
      await recorder.resume();
      if (id !== attempt) {
        cleanup();
        listen.disabled = false;
        return;
      }
      const chunks = [];
      const processor = new AudioWorkletNode(recorder, 'capture');
      let samples = 0;
      processor.port.onmessage = (e) => {
        if (!stop || id !== attempt) return;
        const block = e.data.subarray(0, 80000 - samples);
        chunks.push(block);
        samples += block.length;
        if (samples >= 80000) stop(false);
      };
      recorder.createMediaStreamSource(stream).connect(processor).connect(recorder.destination);
      status.textContent = '正在聆听 · 再点一次结束';
      listen.classList.add('recording');
      listen.disabled = false;
      stop = async (cancel) => {
        cleanup();
        if (cancel) return;
        listen.disabled = true;
        status.textContent = '本机识别中…';
        try {
          const body = new Blob(chunks, { type: 'application/octet-stream' });
          const response = await fetch('/api/listen', { method: 'POST', body });
          const result = response.ok ? await response.json() : { text: '' };
          if (id === attempt && dialog.open) run(result.text);
        } catch {
          status.textContent = '本机识别失败，请重试';
        } finally {
          listen.disabled = false;
        }
      };
      timer = setTimeout(() => stop?.(false), 5000);
    } catch {
      cleanup();
      listen.disabled = false;
      status.textContent = '无法使用麦克风，请检查权限或输入文字';
    }
  };
}
