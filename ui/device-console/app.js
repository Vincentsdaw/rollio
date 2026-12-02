/* Local-only UI. Status reflects detection, never a simulated hardware connection. */
const $ = (id) => document.getElementById(id);
const roles = ['piper_left', 'piper_right', 'wrist_left', 'wrist_right', 'third_person'];
let state = null;
let loadedRevision = null;
let savedBindings = null;
let pending = false;
let lastEventKey = '';
let connectionLost = true;
let bindingSaved = false;
let pollSequence = 0;
const actionNames = { scan: '检测设备', save: '保存对应关系', activate_can: '启用 CAN 接口', inspect: '查询机械臂报告', connect_vr: '连接 VR 服务', preflight: '检查接入条件', start_collect: '启动采集', stop_collect: '停止采集', stop_vr: '停止 VR 服务', viewer: '打开相机识别窗口', start_preview: '开启相机预览', stop_preview: '停止独立预览' };

function text(id, value) { $(id).textContent = value; }
function bindings() { return Object.fromEntries(roles.map(role => [role, $(role).value])); }
function dirty() { return savedBindings && roles.some(role => $(role).value !== savedBindings[role]); }
function options(element, rows, selected, label) {
  const entries = [{ value: '', label: '请选择设备' }];
  if (selected && !rows.some(row => row.id === selected)) entries.push({ value: selected, label: `${selected} · 未检测到` });
  rows.forEach(row => entries.push({ value: row.id, label: label(row) }));
  const signature = JSON.stringify(entries);
  if (element.dataset.options !== signature) {
    element.replaceChildren(...entries.map(entry => { const option = document.createElement('option'); option.value = entry.value; option.textContent = entry.label; return option; }));
    element.dataset.options = signature;
  }
  element.value = selected;
}
function badge(id, value, good = false) { text(id, value); $(id).className = `badge ${good ? 'good' : ''}`; }
function isCanReady(row) { return row && row.up && row.state === 'ERROR-ACTIVE' && row.bitrate === 1000000; }
function setError(id, message) { $(id).hidden = !message; text(id, message || ''); }
function setStep(id, done) { $(id).classList.toggle('done', !!done); }
function refreshControls() {
  const busy = pending || state?.job?.status === 'running';
  const running = state?.processes?.collect?.running;
  const previewing = state?.processes?.preview?.running;
  const configChanged = state && loadedRevision && state.revision !== loadedRevision;
  document.querySelectorAll('button[data-action]').forEach(button => {
    const action = button.dataset.action;
    button.disabled = connectionLost || busy || (configChanged && !['scan', 'stop_collect', 'stop_vr'].includes(action)) || (!!button.dataset.clean && !!dirty()) || (!!button.dataset.confirm && !$(button.dataset.confirm).checked)
      || (!!running && !['scan', 'stop_collect'].includes(action))
      || (previewing && ['save', 'viewer', 'start_preview'].includes(action))
      || (action === 'stop_preview' && !previewing)
      || (action === 'start_preview' && !state?.inventory?.scanned_at)
      || (action === 'stop_vr' && !state?.processes?.vr?.running)
      || (action === 'connect_vr' && !state?.inventory?.adb?.some(row => row.id === $('vr-device').value && row.state === 'device'))
      || (action === 'save' && (!state?.inventory?.scanned_at || roles.some(role => !$(role).value)));
  });
  document.querySelectorAll('select').forEach(select => { select.disabled = connectionLost || busy || running || previewing; });
  $('save-note').classList.toggle('dirty', !!dirty());
  text('save-note', dirty() ? '对应关系已修改，请先保存再执行连接操作。' : bindingSaved ? '对应关系已保存。修改后需重新查询机械臂报告。' : '已载入上次配置，请核对后保存或继续检查。');
}
function render(next) {
  const previousJob = state?.job;
  state = next;
  const initial = loadedRevision === null;
  const saveFinished = previousJob?.action === 'save' && previousJob?.status === 'running' && next.job?.status === 'done';
  if (initial || saveFinished) {
    loadedRevision = next.revision;
    savedBindings = next.bindings;
    if (saveFinished) bindingSaved = true;
  }
  const inventory = next.inventory;
  if (loadedRevision !== next.revision) setError('offline', '配置已被其他程序修改。请刷新页面，重新核对设备对应关系后再操作。');
  roles.forEach(role => {
    const element = $(role);
    const chosen = initial || saveFinished ? next.bindings[role] : element.value;
    options(element, inventory[element.dataset.binding], chosen, row => `${row.id}${row.name ? ' · ' + row.name : ''}`);
  });
  options($('vr-device'), inventory.adb, $('vr-device').value || next.vr_serial || (inventory.adb.length === 1 ? inventory.adb[0].id : ''), row => `${row.id} · ${{ device: '已授权', unauthorized: '请在头显中授权', offline: '离线', no: '无访问权限' }[row.state]}`);
  const armsReady = roles.slice(0, 2).every(role => next.verified[role] && $(role).value === next.bindings[role]);
  roles.slice(0, 2).forEach(role => {
    const row = inventory.can.find(row => row.id === $(role).value);
    const good = isCanReady(row);
    const checked = good && next.verified[role] && $(role).value === next.bindings[role];
    text(`${role}-status`, !inventory.scanned_at ? '等待检测 · 已载入上次接口' : !row ? '未检测到接口 · 请检查 USB-CAN 连接' : checked ? '✓ CAN 就绪 · 本次报告完整' : good ? 'CAN 就绪 · 等待查询机械臂报告' : `待启用 · ${row.state} · ${row.bitrate ? row.bitrate / 1000 + ' kbit/s' : '未配置速率'}`);
    $(`${role}-status`).title = row?.port || '';
    $(`${role}-status`).className = `device-detail ${checked ? 'good' : 'warn'}`;
    $(`${role}-dot`).classList.toggle('good', checked);
  });
  const cameraCount = roles.slice(2).filter(role => inventory[$(role).dataset.binding].some(row => row.id === $(role).value)).length;
  roles.slice(2).forEach(role => {
    const found = inventory[$(role).dataset.binding].some(row => row.id === $(role).value);
    text(`${role}-status`, !inventory.scanned_at ? '等待检测 · 已载入上次设备' : found ? '已发现设备 · 请确认安装位置，取流将在采集时验证' : '未检测到 · 请检查连接或重新选择');
    $(`${role}-status`).className = `device-detail ${found ? 'good' : 'warn'}`;
  });
  const vrReady = next.vr_serial && next.vr_port && inventory.adb.some(row => row.id === next.vr_serial && row.state === 'device');
  badge('arms-badge', armsReady ? '报告已确认' : inventory.scanned_at ? '待检查' : '待检测', armsReady);
  badge('cameras-badge', inventory.scanned_at ? `${cameraCount} / 3 已发现` : '待检测', cameraCount === 3);
  badge('vr-badge', vrReady ? '端口已监听' : '待连接', vrReady);
  text('vr-status', vrReady ? '已为所选头显建立转发，服务端口已监听；请在头显中打开遥操作应用。' : '使用 USB 连接头显，并在头显中允许 USB 调试。');
  setError('can-error', inventory.errors.can);
  setError('camera-error', [inventory.errors.realsense, inventory.errors.video].filter(Boolean).join('；'));
  setError('adb-error', inventory.errors.adb);
  text('scan-time', inventory.scanned_at ? `上次检测 ${inventory.scanned_at}` : '尚未检测');
  text('device-count', `${inventory.can.length + inventory.realsense.length + inventory.video.length + inventory.adb.length} 个接口 / 设备`);
  const running = next.processes.collect?.running;
  text('overview-title', running ? '采集进程正在运行' : inventory.scanned_at ? '设备检测完成，继续完成接入检查' : '等待设备检测');
  text('overview-detail', running ? '录制和保存状态请查看采集工作台；停止后请确认两臂静止。' : inventory.scanned_at ? '按照右侧进度完成检查，设备缺失和连接问题会显示在对应区域。' : '接好设备电源与数据线，然后点击检测按钮。');
  const job = next.job;
  $('job-banner').hidden = !job;
  if (job) {
    $('job-banner').className = `alert ${job.status === 'failed' ? 'error' : ''}`;
    text('job-banner', job.status === 'running' ? `正在${actionNames[job.action]}……请稍候。` : job.status === 'failed' ? job.error : `${actionNames[job.action]}完成。`);
  }
  text('config-path', next.config);
  text('output', next.output);
  $('collect-link').href = next.collect_url;
  $('collect-link').hidden = !running;
  document.querySelector('[data-action="stop_collect"]').hidden = !running;
  const previewing = next.processes.preview?.running;
  const mode = running ? 'collect' : previewing ? 'standalone' : null;
  const iframe = $('preview-frame');
  if (mode) {
    const target = `/monitor?source=${mode}`;
    if (iframe.getAttribute('src') !== target) iframe.setAttribute('src', target);
  } else if (iframe.hasAttribute('src')) iframe.removeAttribute('src');
  iframe.hidden = !mode;
  $('preview-empty').hidden = !!mode;
  badge('preview-mode', running ? '采集预览' : previewing ? '独立预览 · 不录制' : '未启动', !!mode);
  document.querySelector('[data-action="start_preview"]').hidden = !!running || !!previewing;
  document.querySelector('[data-action="stop_preview"]').hidden = !previewing;
  text('collect-state', running ? '采集进程运行中。请打开工作台确认实时画面与设备状态。' : next.processes.collect ? `采集已退出，退出码 ${next.processes.collect.exit_code}。请查看运行日志。` : '尚未启动采集');
  if (job?.action === 'start_collect' && job.status === 'done') $('launch-confirm').checked = false;
  setStep('step-scan', inventory.scanned_at);
  setStep('step-save', bindingSaved && !dirty());
  setStep('step-arms', armsReady && !dirty());
  setStep('step-vr', vrReady);
  setStep('step-launch', running);
  const eventKey = JSON.stringify(next.logs);
  if (eventKey !== lastEventKey) {
    const events = $('events');
    const atBottom = events.scrollHeight - events.scrollTop - events.clientHeight < 40;
    events.replaceChildren(...next.logs.map(entry => {
      const row = document.createElement('div'); row.className = 'event';
      const time = document.createElement('time'); time.textContent = entry.time;
      const message = document.createElement('span'); message.textContent = entry.message;
      row.append(time, message); return row;
    }));
    if (atBottom) events.scrollTop = events.scrollHeight;
    lastEventKey = eventKey;
  }
  text('process-log', Object.entries(next.processes).map(([key, process]) => `${({collect:'采集', vr:'VR 服务', preview:'相机预览'})[key] || key} · ${process.running ? '运行中' : '已退出 (' + process.exit_code + ')'}\n${process.log}\n\n${process.tail}`).join('\n\n————————————\n\n') || '服务尚未启动。');
  refreshControls();
}
async function request(url, options = {}) {
  const response = await fetch(url, { ...options, signal: AbortSignal.timeout(12000) });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || '请求失败');
  return result;
}
async function poll() {
  const sequence = ++pollSequence;
  try {
    const result = await request('/api/state');
    if (sequence !== pollSequence) return;
    connectionLost = false;
    $('offline').hidden = true;
    render(result);
  } catch (error) {
    if (sequence !== pollSequence) return;
    connectionLost = true;
    setError('offline', `接入台连接中断：${error.message}。设备状态未更新，请检查服务是否运行。`);
    refreshControls();
  }
}
async function perform(action) {
  if (pending) return;
  pending = true;
  refreshControls();
  try {
    const payload = { action, revision: loadedRevision };
    if (action === 'save') Object.assign(payload, { bindings: bindings(), revision: loadedRevision });
    if (['activate_can', 'inspect'].includes(action)) payload.confirmed = $('arms-confirm').checked;
    if (action === 'start_collect') payload.confirmed = $('launch-confirm').checked;
    if (action === 'connect_vr') payload.serial = $('vr-device').value;
    await request('/api/action', { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Console-Token': state.token }, body: JSON.stringify(payload) });
    // Keep the previous running action so an immediately completed save still reloads bindings.
    state.job = { action, status: 'running' };
    await poll();
  } catch (error) {
    setError('offline', error.message);
  } finally {
    pending = false;
    refreshControls();
  }
}
document.querySelectorAll('[data-action]').forEach(button => button.addEventListener('click', () => perform(button.dataset.action)));
document.querySelectorAll('select,input').forEach(element => element.addEventListener('change', () => {
  if (element.dataset.binding) {
    $('arms-confirm').checked = false;
    $('launch-confirm').checked = false;
    bindingSaved = false;
  }
  refreshControls();
}));
async function loop() { await poll(); window.setTimeout(loop, 1600); }
refreshControls();
loop();

window.addEventListener('message', event => {
  const frame = $('preview-frame');
  if (event.origin !== window.location.origin || event.source !== frame.contentWindow) return;
  if (event.data?.type === 'rollio-preview-height' && Number.isFinite(event.data.height)) {
    frame.style.height = `${Math.max(250, Math.min(2400, event.data.height + 8))}px`;
  }
});
