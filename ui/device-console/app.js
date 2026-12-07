/* Local-only UI. Status reflects detection, never a simulated hardware connection. */
const $ = (id) => document.getElementById(id);
const roles = ['piper_left', 'piper_right', 'wrist_left', 'wrist_right', 'third_person'];
let state = null;
let loadedRevision = null;
let savedBindings = null;
let pending = false;
let lastEventKey = '';
let connectionLost = true;
let pollSequence = 0;
let submittedSave = null;
let submittedTask = null;
let savedTask = null;
let recordingSession = null;
let recordingUpdate = null;
const actionNames = { scan: '检测设备', save: '保存对应关系', save_collection_task: '保存采集任务', discard_recent_episode: '撤销最近保存', activate_can: '启用 CAN 接口', inspect: '查询机械臂报告', connect_vr: '连接 VR 服务', preflight: '检查接入条件', start_collect: '启动采集', stop_collect: '停止采集', stop_vr: '停止 VR 服务', viewer: '打开相机识别窗口', start_preview: '开启相机预览', stop_preview: '停止独立预览' };

function text(id, value) { $(id).textContent = value; }
function bindings() { return Object.fromEntries(roles.map(role => [role, $(role).value])); }
function dirty() { return savedBindings && roles.some(role => $(role).value !== savedBindings[role]); }
function taskDraft() {
  const selection = $('task-select').value;
  return { selection, name: $('task-name').value.trim(), output_path: $('task-output').value.trim(),
    prompt: $('task-prompt').value.trim() };
}
function taskDirty() {
  const draft = taskDraft();
  return !!savedTask && (draft.name !== savedTask.name || draft.output_path !== savedTask.output_path
    || draft.prompt !== savedTask.prompt || draft.selection !== savedTask.name);
}
function selectTask(name) {
  const output = Object.entries(state.collection.tasks).find(([task]) => task === name)?.[1];
  $('task-select').value = name;
  $('task-name').value = name;
  $('task-output').value = output || '';
  $('task-prompt').value = Object.entries(state.collection.prompts || {}).find(([task]) => task === name)?.[1] || '';
}
function loadTaskEditor(next) {
  savedTask = next.collection?.editable
    ? { name: next.collection.active, output_path: next.output, prompt: next.collection.prompts?.[next.collection.active] || '' }
    : null;
  $('task-editor').hidden = !savedTask;
  const hasPrompts = !!next.collection?.prompts;
  $('task-prompt').hidden = !hasPrompts;
  $('task-prompt-label').hidden = !hasPrompts;
  if (!savedTask) return;
  $('task-select').replaceChildren(...[
    ...Object.keys(next.collection.tasks).map(name => new Option(name, name)),
    new Option('新建任务…', ''),
  ]);
  selectTask(savedTask.name);
}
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
function badge(id, value, tone = false) {
  text(id, value);
  const suffix = tone === true ? 'good' : tone || '';
  $(id).className = `badge ${suffix}`.trim();
}
function isCanReady(row) { return !!(row && row.up && row.state === 'ERROR-ACTIVE' && row.bitrate === 1000000); }
function setError(id, message) { $(id).hidden = !message; text(id, message || ''); }
function setStep(id, done) { $(id).classList.toggle('done', !!done); }
function summarizeMissing(next, armsReady, cameraCount, vrReady) {
  const inventory = next.inventory;
  const missing = [];
  let armsFound = 0;
  let armsCanUp = 0;
  roles.slice(0, 2).forEach((role, idx) => {
    const label = idx === 0 ? '左机械臂 CAN' : '右机械臂 CAN';
    const row = inventory.can.find(item => item.id === $(role).value);
    if (row) {
      armsFound += 1;
      if (isCanReady(row)) armsCanUp += 1;
    } else {
      missing.push(label);
    }
  });
  const camLabels = ['左腕相机', '右腕相机', '第三视角'];
  roles.slice(2).forEach((role, idx) => {
    const kind = $(role).dataset.binding;
    if (!inventory[kind].some(item => item.id === $(role).value)) missing.push(camLabels[idx]);
  });
  const vrAuthorized = inventory.adb.some(row => row.state === 'device');
  const vrUnauthorized = !vrAuthorized && inventory.adb.some(row => row.state === 'unauthorized');
  if (!vrAuthorized) missing.push(vrUnauthorized ? 'VR 头显（待在头显中授权）' : 'VR 头显');
  const scanErrors = Object.values(inventory.errors || {}).filter(Boolean);
  return { missing, scanErrors, armsFound, armsCanUp, armsReady, cameraCount, vrReady, vrAuthorized, vrUnauthorized };
}
function renderChips(summary, scanned) {
  const container = $('overview-chips');
  if (!container) return;
  const items = !scanned
    ? [
        { label: '机械臂 CAN', value: '待检测', status: 'idle' },
        { label: '三路相机', value: '待检测', status: 'idle' },
        { label: 'VR 头显', value: '待检测', status: 'idle' },
      ]
    : [
        {
          label: '机械臂 CAN',
          value: summary.armsReady ? '2 / 2 已确认' : `${summary.armsFound} / 2 已发现`,
          status: summary.armsReady ? 'good' : summary.armsFound === 2 ? 'info' : 'warn',
        },
        {
          label: '三路相机',
          value: `${summary.cameraCount} / 3 已发现`,
          status: summary.cameraCount === 3 ? 'good' : 'warn',
        },
        {
          label: 'VR 头显',
          value: summary.vrReady ? '已连接' : summary.vrAuthorized ? '已授权·待启动' : summary.vrUnauthorized ? '待头显授权' : '未接入',
          status: summary.vrReady ? 'good' : summary.vrAuthorized ? 'info' : 'warn',
        },
      ];
  container.replaceChildren(...items.map(item => {
    const chip = document.createElement('span');
    chip.className = 'overview-chip';
    chip.dataset.status = item.status;
    const dot = document.createElement('i');
    dot.className = 'chip-dot';
    const label = document.createElement('span');
    label.textContent = `${item.label} `;
    const strong = document.createElement('strong');
    strong.textContent = item.value;
    chip.append(dot, label, strong);
    return chip;
  }));
}
function refreshControls() {
  const busy = pending || state?.job?.status === 'running';
  const running = state?.processes?.collect?.running;
  const previewing = state?.processes?.preview?.running;
  const configChanged = state && loadedRevision && state.revision !== loadedRevision;
  const changingTask = taskDirty();
  const draftTask = taskDraft();
  const taskLocked = connectionLost || busy || !!running || !!configChanged;
  const lastSave = state?.processes?.collect?.last_save;
  const recordingState = $('recording-banner').dataset.state;
  document.querySelectorAll('button[data-action]').forEach(button => {
    const action = button.dataset.action;
    button.disabled = connectionLost || busy || (configChanged && !['scan', 'stop_collect', 'stop_vr', 'stop_preview'].includes(action)) || (button.hasAttribute('data-clean') && !!dirty()) || (!!button.dataset.confirm && !$(button.dataset.confirm).checked)
      || (!!running && !['scan', 'stop_collect', 'discard_recent_episode'].includes(action))
      || (previewing && ['save', 'viewer', 'start_preview'].includes(action))
      || (action === 'stop_preview' && !previewing)
      || (action === 'start_preview' && !state?.inventory?.scanned_at)
      || (action === 'stop_vr' && !state?.processes?.vr?.running)
      || (action === 'connect_vr' && !state?.inventory?.adb?.some(row => row.id === $('vr-device').value && row.state === 'device'))
      || (action === 'save_collection_task' && (!savedTask || !changingTask || !draftTask.name || !draftTask.output_path || !!dirty()))
      || (action === 'discard_recent_episode' && (!lastSave || ['recording', 'pending'].includes(recordingState)))
      || (action === 'start_collect' && changingTask)
      || (action === 'save' && (!dirty() || !state?.inventory?.scanned_at || roles.some(role => !$(role).value)));
  });
  document.querySelectorAll('select').forEach(select => { select.disabled = connectionLost || busy || running || (previewing && select.hasAttribute('data-binding')); });
  for (const id of ['task-select', 'task-name', 'task-output', 'task-prompt', 'task-cancel']) $(id).disabled = taskLocked;
  $('undo-last-save').hidden = !lastSave;
  $('task-cancel').hidden = !changingTask;
  text('task-hint', running ? '停止采集服务后可切换任务。'
    : changingTask ? '保存并使用后，下次采集会写入所选目录。' : '');
  $('reload-config').hidden = !configChanged;
  $('reload-config').disabled = connectionLost || busy;
  $('preview-edit-hint').hidden = !previewing;
  $('save-note').classList.toggle('dirty', !!dirty());
  $('save').hidden = !dirty();
  text('save-note', !state ? '正在读取设备配置' : dirty() ? '对应关系已修改，请先保存再执行连接操作。' : '使用已保存的机械臂和相机对应关系。更换接口或相机位置时才需修改。');
}
function renderRecording() {
  const process = state?.processes?.collect;
  const running = process?.running;
  const guide = state?.episode_guide;
  const key = guide?.trigger || '录制键';
  const abort = guide?.abort || '丢弃键';
  const fresh = !connectionLost && running && recordingUpdate && Date.now() - recordingUpdate.receivedAt < 5000;
  const summary = fresh ? recordingUpdate : {
    state: connectionLost || running ? 'unknown' : 'stopped',
    title: connectionLost ? '接入台连接中断 · 录制状态未知' : running ? '采集服务已启动 · 等待实时录制状态' : '采集服务未启动 · 不能录制',
    hint: connectionLost || running ? '尚未收到实时录制状态，不能确认是否已开始或结束；请检查连接和运行日志，不要连续按 X 猜测。'
      : '每次工作会话先启动一次采集服务。启动后留在本页即可用手柄录制，不必另开采集界面；连续录多条无需重复启动。',
    elapsed: '', receipt: ''
  };
  $('recording-banner').dataset.state = summary.state;
  text('recording-title', summary.title);
  text('recording-time', summary.elapsed ? `本段 ${summary.elapsed}` : '');
  text('recording-hint', summary.hint);
  text('recording-keys', `手柄：${key} 开始录制 → ${key} 结束录制 → ${key} 确认保存；${abort} 丢弃。${guide ? `每次保持至少 ${guide.hold_ms} ms 后松开。` : ''}`);
  const discarded = state?.last_discard;
  text('recording-receipt', discarded && !process?.last_save
    ? `已撤销第 ${discarded.episode} 集 · 数据集剩余 ${discarded.remaining} 集`
    : summary.receipt);
  const groups = fresh && Array.isArray(recordingUpdate.teleop) ? recordingUpdate.teleop : [];
  const panel = $('teleop-status');
  panel.replaceChildren();
  if (!groups.length) {
    const title = document.createElement('strong'); title.textContent = '机械臂状态未知 · 等待实时反馈';
    const hint = document.createElement('p'); hint.textContent = '左臂：未知；右臂：未知。开始新录制需要双臂 CommandFollowing 且跟随许可有效。启动采集服务后显示模式，右 A 的实际切换以设备反馈为准。';
    panel.append(title, hint);
  }
  for (const group of groups) {
    if (!group || typeof group.title !== 'string' || !Array.isArray(group.members)) continue;
    const expired = !group.stale && (!Number.isFinite(group.expiresAt) || Date.now() > group.expiresAt);
    const section = document.createElement('section'); section.dataset.ready = String(group.ready === true && !expired);
    const title = document.createElement('strong'); title.textContent = expired ? '机械臂状态已过期 · 无法确认跟随许可' : group.title; section.append(title);
    const members = document.createElement('div'); members.className = 'teleop-members';
    for (const member of group.members) { const row = document.createElement('span'); row.textContent = expired ? `${String(member).split('：')[0]}：未知（反馈超时）` : String(member); members.append(row); }
    section.append(members);
    for (const value of expired ? ['状态未更新，请检查服务连接。'] : [group.hint, group.toggle]) { if (typeof value !== 'string' || !value) continue; const row = document.createElement('p'); row.textContent = value; section.append(row); }
    panel.append(section);
  }

  const lines = (process?.tail || '').split('\n');
  const lastEvent = lines.filter(line => /episode start blocked|\[RECORDING\]/.test(line)).at(-1);
  const blocked = lastEvent?.includes('episode start blocked');
  setError('recording-warning', blocked ? `最近一次开始录制被拒绝：${lastEvent.includes('following permits') ? '双臂控制组没有有效的跟随许可，请核对双臂跟随状态及设备健康。' : lastEvent.includes('backpressure') ? '采集管线忙，请等待并查看运行日志。' : lastEvent} 此次按键没有开始录制。` : null);
}
function render(next) {
  const hadDraft = !!dirty();
  const hadTaskDraft = taskDirty();
  state = next;
  const initial = loadedRevision === null;
  const saveFinished = submittedSave && next.job?.action === 'save' && next.job?.status === 'done'
    && roles.every(role => next.bindings[role] === submittedSave[role]);
  const taskSaveFinished = submittedTask && next.job?.action === 'save_collection_task' && next.job?.status === 'done'
    && next.collection?.active === submittedTask.name && next.output === submittedTask.output_path
    && (next.collection.prompts?.[submittedTask.name] || '') === (submittedTask.prompt || '');
  const externalUpdate = !initial && loadedRevision !== next.revision;
  const adoptConfig = initial || saveFinished || taskSaveFinished
    || (externalUpdate && !hadDraft && !hadTaskDraft && !submittedSave && !submittedTask);
  if (adoptConfig) {
    loadedRevision = next.revision;
    savedBindings = {...next.bindings};
    if (saveFinished) submittedSave = null;
    if (taskSaveFinished) submittedTask = null;
    if (!hadTaskDraft || taskSaveFinished || initial) loadTaskEditor(next);
    if (externalUpdate) {
      if (!taskSaveFinished) $('arms-confirm').checked = false;
      $('launch-confirm').checked = false;
    }
  }
  if (next.job?.action === 'save' && next.job?.status === 'failed') submittedSave = null;
  if (next.job?.action === 'save_collection_task' && next.job?.status === 'failed') submittedTask = null;
  const inventory = next.inventory;
  setError('config-conflict', loadedRevision !== next.revision
    ? '配置已被其他程序修改。已保留你尚未保存的选择；请点击“载入已保存配置”重新核对。' : null);
  roles.forEach(role => {
    const element = $(role);
    const chosen = adoptConfig ? next.bindings[role] : element.value;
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
    $(`${role}-dot`).classList.toggle('good', !!checked);
    $(`${role}-dot`).classList.toggle('warn', Boolean(inventory.scanned_at && !checked));
  });
  const handLabels = {left_controller: '左手柄', right_controller: '右手柄'};
  const armLabels = {piper_left: '逻辑左臂', piper_right: '逻辑右臂'};
  text('control-routes', next.control_routes?.length
    ? '已保存的控制映射：' + next.control_routes.map(route => `${handLabels[route.controller] || route.controller} → ${armLabels[route.device] || route.device} → ${route.interface}`).join('；') + '。物理左右仍需现场核对。'
    : '控制映射尚未载入；CAN 编号本身不代表物理左右。');
  const cameraCount = roles.slice(2).filter(role => inventory[$(role).dataset.binding].some(row => row.id === $(role).value)).length;
  roles.slice(2).forEach(role => {
    const found = inventory[$(role).dataset.binding].some(row => row.id === $(role).value);
    text(`${role}-status`, !inventory.scanned_at ? '等待检测 · 已载入上次设备' : found ? '已发现设备 · 请确认安装位置，取流将在采集时验证' : '未检测到 · 请检查连接或重新选择');
    $(`${role}-status`).className = `device-detail ${found ? 'good' : 'warn'}`;
  });
  const vrReady = next.vr_serial && next.vr_port && inventory.adb.some(row => row.id === next.vr_serial && row.state === 'device');
  const summary = summarizeMissing(next, armsReady, cameraCount, vrReady);
  badge('arms-badge', armsReady ? '报告已确认' : inventory.scanned_at ? (summary.armsFound < 2 ? `缺少 ${2 - summary.armsFound} 路` : '待检查') : '待检测', armsReady ? 'good' : inventory.scanned_at && summary.armsFound < 2 ? 'warn' : false);
  badge('cameras-badge', inventory.scanned_at ? `${cameraCount} / 3 已发现` : '待检测', cameraCount === 3 ? 'good' : inventory.scanned_at ? 'warn' : false);
  badge('vr-badge', vrReady ? '端口已监听' : inventory.scanned_at ? (summary.vrAuthorized ? '待连接' : summary.vrUnauthorized ? '待授权' : '未接入') : '待连接', vrReady ? 'good' : inventory.scanned_at && !summary.vrAuthorized ? 'warn' : false);
  text('vr-status', vrReady ? '已为所选头显建立转发，服务端口已监听；请在头显中打开遥操作应用。' : '使用 USB 连接头显，并在头显中允许 USB 调试。');
  setError('can-error', inventory.errors.can);
  setError('camera-error', [inventory.errors.realsense, inventory.errors.video].filter(Boolean).join('；'));
  setError('adb-error', inventory.errors.adb);
  text('scan-time', inventory.scanned_at ? `上次检测 ${inventory.scanned_at}` : '尚未检测');
  text('device-count', `${inventory.can.length + inventory.realsense.length + inventory.video.length + inventory.adb.length} 个接口 / 设备`);
  const running = next.processes.collect?.running;
  const overview = $('overview');
  if (running) {
    if (overview) overview.dataset.state = 'running';
    text('overview-title', '采集进程正在运行');
    text('overview-detail', '录制和保存状态请查看顶部状态栏或采集工作台；停止后请确认两臂静止。');
  } else if (!inventory.scanned_at) {
    if (overview) overview.dataset.state = 'idle';
    text('overview-title', '等待设备检测');
    text('overview-detail', '接好机械臂 USB-CAN、三路相机与 VR 头显后，点击右上角「检测所有设备」。');
  } else if (summary.missing.length > 0 || summary.scanErrors.length > 0) {
    if (overview) overview.dataset.state = 'missing';
    const noneFound = summary.armsFound === 0 && cameraCount === 0 && !summary.vrAuthorized && !summary.vrUnauthorized;
    text('overview-title', noneFound ? '已扫描 · 未检测到任何必要设备' : '已扫描 · 缺少必要设备');
    const detailParts = [];
    if (summary.missing.length > 0) detailParts.push(`未检测到：${summary.missing.join('、')}`);
    if (summary.scanErrors.length > 0) detailParts.push(`检测报错：${summary.scanErrors.join('；')}`);
    detailParts.push('请检查电源、USB-CAN 或数据线后重新检测。');
    text('overview-detail', detailParts.join('。'));
  } else if (!armsReady || !vrReady) {
    if (overview) overview.dataset.state = 'partial';
    text('overview-title', '必要设备已全部发现 · 请完成连接与检查');
    const todo = [];
    if (!armsReady) todo.push(summary.armsCanUp < 2 ? '启用 CAN 接口并查询两臂报告' : '查询两臂报告');
    if (!vrReady) todo.push('连接 VR 服务');
    text('overview-detail', `下一步：${todo.join('，然后')}。`);
  } else {
    if (overview) overview.dataset.state = 'ready';
    text('overview-title', '所有必要设备已就绪');
    text('overview-detail', '机械臂报告完整、三路相机与 VR 均已就绪，可在右侧确认现场安全后启动采集服务。');
  }
  renderChips(summary, !!inventory.scanned_at);
  const job = next.job;
  $('job-banner').hidden = !job;
  if (job) {
    const scanWarn = job.action === 'scan' && job.status === 'done' && (summary.missing.length > 0 || summary.scanErrors.length > 0);
    $('job-banner').className = `alert ${job.status === 'failed' ? 'error' : scanWarn ? 'warn' : ''}`.trim();
    text('job-banner', job.status === 'running'
      ? (job.action === 'stop_collect'
        ? '正在停止采集并等待设备安全退出……'
        : `正在${actionNames[job.action]}……请稍候。`)
      : job.status === 'failed'
        ? job.error
        : scanWarn
          ? `扫描已结束，但缺少必要设备（${summary.missing.join('、') || '存在检测报错'}）。请接入设备后重新检测。`
          : job.action === 'scan'
            ? '扫描完成：已检测到全部 2 路机械臂 CAN、3 路相机与 VR 头显。'
            : `${actionNames[job.action]}完成。`);
  }
  text('config-path', next.config);
  text('active-task', next.collection?.active || '未命名');
  text('output', next.output);
  const prompt = next.collection?.prompts?.[next.collection.active];
  $('active-prompt').hidden = !prompt;
  text('active-prompt', prompt ? `批次提示词：${prompt}` : '');
  $('collect-link').href = next.collect_url;
  $('collect-link').hidden = !running;
  document.querySelector('[data-action="stop_collect"]').hidden = !running;
  const previewing = next.processes.preview?.running;
  const mode = running ? 'collect' : previewing ? 'standalone' : null;
  const iframe = $('preview-frame');
  if (mode) {
    const session = next.processes[running ? 'collect' : 'preview']?.log || '';
    const target = `/monitor?source=${mode}&session=${encodeURIComponent(session)}`;
    if (iframe.getAttribute('src') !== target) iframe.setAttribute('src', target);
  } else if (iframe.hasAttribute('src')) iframe.removeAttribute('src');
  iframe.hidden = !mode;
  $('preview-empty').hidden = !!mode;
  const failedPreview = !mode && next.processes.preview?.exit_code != null && next.processes.preview.exit_code !== 0;
  $('preview-empty').dataset.error = String(failedPreview);
  $('preview-empty').querySelector('strong').textContent = failedPreview ? '相机预览启动失败' : '相机画面将在这里显示';
  $('preview-empty').querySelector('p').textContent = failedPreview
    ? next.processes.preview.error || next.processes.preview.tail || '请展开运行日志查看失败原因。'
    : '检测设备并核对相机位置后，即可开启预览。正式采集启动后，无需再次打开相机。';
  badge('preview-mode', running ? '采集预览' : previewing ? '独立预览 · 不录制' : '未启动', running || previewing ? 'good' : false);
  document.querySelector('[data-action="start_preview"]').hidden = !!running || !!previewing;
  document.querySelector('[data-action="stop_preview"]').hidden = !previewing;
  const session = running ? next.processes.collect.log : null;
  if (session !== recordingSession) { recordingSession = session; recordingUpdate = null; }
  renderRecording();
  const guide = next.episode_guide;
  text('episode-buttons', guide
    ? `录制／停止／确认：${guide.trigger}；丢弃：${guide.abort}。每次按住至少 ${guide.hold_ms} ms，松开后再按，不要同时按两个键。${guide.mode ? `跟随模式键：${guide.mode}。` : ''}`
    : '无法从当前配置确定手柄按键，请核对控制组配置和操作文档。');
  text('collect-state', running ? '采集进程运行中。请打开工作台确认实时画面与设备状态。' : next.processes.collect ? `采集已退出，退出码 ${next.processes.collect.exit_code}。请查看运行日志。` : '尚未启动采集');
  if (running) $('launch-confirm').checked = false;
  setStep('step-scan', inventory.scanned_at && summary.missing.length === 0 && summary.scanErrors.length === 0);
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
    renderRecording();
  }
}
async function perform(action) {
  const button = document.querySelector(`button[data-action="${action}"]`);
  if (pending || !button || button.disabled) return;
  const lastSave = state?.processes?.collect?.last_save;
  if (action === 'discard_recent_episode' && (!lastSave ||
    !window.confirm(`将撤销 ${lastSave.output} 中刚保存的一集。该集会移出训练数据集并保留恢复副本。继续吗？`))) return;
  pending = true;
  ++pollSequence; // Ignore state requests begun before this action.
  setError('action-error', null);
  refreshControls();
  try {
    const payload = { action, revision: loadedRevision };
    if (action === 'save') {
      submittedSave = bindings();
      Object.assign(payload, { bindings: submittedSave, revision: loadedRevision });
    }
    if (action === 'save_collection_task') {
      submittedTask = taskDraft();
      if (!state.collection?.prompts) delete submittedTask.prompt;
      Object.assign(payload, submittedTask);
    }
    if (action === 'discard_recent_episode') payload.receipt_id = lastSave.id;
    if (['activate_can', 'inspect'].includes(action)) payload.confirmed = $('arms-confirm').checked;
    if (action === 'start_collect') payload.confirmed = $('launch-confirm').checked;
    if (action === 'connect_vr') payload.serial = $('vr-device').value;
    await request('/api/action', { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Console-Token': state.token }, body: JSON.stringify(payload) });
    ++pollSequence;
    await poll();
  } catch (error) {
    submittedSave = null;
    submittedTask = null;
    setError('action-error', error.message);
  } finally {
    pending = false;
    refreshControls();
  }
}
$('reload-config').addEventListener('click', () => {
  if (!state || pending || state.job?.status === 'running') return;
  loadedRevision = null;
  submittedSave = null;
  submittedTask = null;
  $('arms-confirm').checked = false;
  $('launch-confirm').checked = false;
  render(state);
});
$('task-select').addEventListener('change', () => selectTask($('task-select').value));
$('task-cancel').addEventListener('click', () => {
  selectTask(savedTask.name);
  refreshControls();
});
for (const id of ['task-name', 'task-output', 'task-prompt']) $(id).addEventListener('input', refreshControls);
document.querySelectorAll('[data-action]').forEach(button => button.addEventListener('click', () => perform(button.dataset.action)));
document.querySelectorAll('select,input').forEach(element => element.addEventListener('change', () => {
  if (element.dataset.binding) {
    $('arms-confirm').checked = false;
    $('launch-confirm').checked = false;
  }
  if (taskDirty()) $('launch-confirm').checked = false;
  refreshControls();
}));
async function loop() {
  await poll();
  const fast = pending || state?.job?.status === 'running';
  window.setTimeout(loop, fast ? 350 : 1600);
}
refreshControls();
loop();

window.addEventListener('message', event => {
  const frame = $('preview-frame');
  if (event.origin !== window.location.origin || event.source !== frame.contentWindow) return;
  const message = event.data;
  if (message?.type === 'rollio-recording-status' && state?.processes?.collect?.running
      && message.session === recordingSession && ['idle', 'recording', 'pending', 'unknown'].includes(message.state)
      && ['title', 'hint', 'receipt', 'elapsed'].every(key => typeof message[key] === 'string')) {
    recordingUpdate = {...message, receivedAt: Date.now()};
    renderRecording();
    refreshControls();
  }
  if (event.data?.type === 'rollio-preview-height'  && Number.isFinite(event.data.height)) {
    frame.style.height = `${Math.max(250, Math.min(2400, event.data.height + 8))}px`;
  }
});
