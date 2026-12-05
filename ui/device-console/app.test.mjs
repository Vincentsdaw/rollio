import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
const require = createRequire(new URL('../web/package.json', import.meta.url));
const { JSDOM } = require('jsdom');
const html = readFileSync(new URL('./index.html', import.meta.url), 'utf8');
const script = readFileSync(new URL('./app.js', import.meta.url), 'utf8');
function fixture() {
  return { token: 'local-test-token', revision: 'version-1', config: '/local/config.toml', output: './output', collect_url: 'http://127.0.0.1:3000',
    bindings: { piper_left: 'can0', piper_right: 'can1', wrist_left: 'left-camera', wrist_right: 'right-camera', third_person: '/dev/video0' },
    inventory: { can: [], realsense: [], video: [], adb: [], errors: {}, scanned_at: null },
    verified: {}, processes: {}, logs: [{time:'10:00:00',message:'等待检测'}], job: null, vr_serial: null, vr_port: false };
}
async function mount(state = fixture()) {
  const dom = new JSDOM(html, {url: 'http://127.0.0.1:8766', runScripts:'outside-only'});
  const calls = [];
  dom.window.setTimeout = () => 1;
  dom.window.AbortSignal.timeout = () => undefined;
  dom.window.fetch = async (url, options) => {
    calls.push({url, options});
    if (url === '/api/action') {
      const payload = JSON.parse(options.body);
      if (payload.action === 'save') { state.bindings = payload.bindings; state.revision = 'version-2'; }
      if (payload.action === 'save_collection_task') {
        if (payload.selection && payload.selection !== payload.name) delete state.collection.tasks[payload.selection];
        state.collection.tasks[payload.name] = payload.output_path;
        state.collection.prompts ||= {};
        state.collection.prompts[payload.name] = payload.prompt;
        state.collection.active = payload.name;
        state.output = payload.output_path;
        state.revision += '-task';
      }
      state.job = {action:payload.action,status:'done'};
      return {ok:true,json: async () => ({accepted:true})};
    }
    return {ok:true,json:async () => structuredClone(state)};
  };
  dom.window.eval(script);
  await new Promise(resolve => setImmediate(resolve));
  return {dom, state, calls, $: id => dom.window.document.getElementById(id)};
}
function readyInventory(state) {
  state.inventory = {can:[{id:'can0',up:true,state:'ERROR-ACTIVE',bitrate:1000000},{id:'can1',up:true,state:'ERROR-ACTIVE',bitrate:1000000}],realsense:[{id:'left-camera'},{id:'right-camera'}],video:[{id:'/dev/video0'}],adb:[{id:'headset',state:'device'}],scanned_at:'10:01:00',errors:{}};
}
test('initial page never claims historical devices are currently ready', async () => {
  const {dom,$,calls} = await mount();
  assert.match($('piper_left-status').textContent,/等待检测/);
  assert.equal($('piper_left').value,'can0');
  assert.equal(dom.window.document.querySelector('[data-action="start_collect"]').disabled,true);
  assert.equal(calls.length,1);
  dom.window.close();
});
test('mapping edits survive polling and disable connection actions until saved', async () => {
  const state = fixture(); readyInventory(state);
  const {dom,$} = await mount(state);
  $('piper_left').value = 'can1';
  $('piper_left').dispatchEvent(new dom.window.Event('change'));
  await dom.window.eval('poll()');
  assert.equal($('piper_left').value,'can1');
  assert.match($('save-note').textContent,/请先保存/);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  dom.window.close();
});
test('save completion updates revision, including an immediately completed job', async () => {
  const state = fixture(); readyInventory(state);
  const {dom,$,calls} = await mount(state);
  $('piper_left').value = 'can1'; $('piper_right').value = 'can0';
  $('piper_left').dispatchEvent(new dom.window.Event('change'));
  assert.equal($('save').hidden,false);
  await dom.window.eval('perform("save")');
  await dom.window.eval('perform("scan")');
  assert.equal(JSON.parse(calls.filter(call => call.url === '/api/action')[1].options.body).revision,'version-2');
  assert.equal($('save').hidden,true);
  assert.equal($('save').disabled,true);
  assert.equal(dom.window.eval('dirty()'),false);
  assert.match($('save-note').textContent,/已保存/);
  assert.equal(calls.find(call => call.url === '/api/action').options.headers['X-Console-Token'],'local-test-token');
  dom.window.close();
});
test('unauthorized headset is visible but cannot connect', async () => {
  const state = fixture(); readyInventory(state); state.inventory.adb[0].state='unauthorized';
  const {dom,$} = await mount(state);
  assert.match($('vr-device').textContent,/请在头显中授权/);
  assert.equal(dom.window.document.querySelector('[data-action="connect_vr"]').disabled,true);
  dom.window.close();
});
test('connection failure disables all mutating actions', async () => {
  const {dom,$} = await mount();
  dom.window.fetch = async () => { throw new Error('offline'); };
  await dom.window.eval('poll()');
  assert.equal($('offline').hidden,false);
  assert.match($('offline').textContent,/连接中断/);
  assert.ok([...dom.window.document.querySelectorAll('button[data-action]')].every(button => button.disabled));
  dom.window.close();
});
test('hardware logs render as text without HTML injection', async () => {
  const state=fixture(); state.logs[0].message='<img src=x onerror="alert(1)">';
  const {dom,$}=await mount(state);
  assert.equal($('events').querySelector('img'),null);
  assert.match($('events').textContent,/<img/);
  dom.window.close();
});
test('running collection shows graceful stop and locks bindings', async () => {
  const state=fixture(); state.processes.collect={running:true,exit_code:null,log:'/tmp/log',tail:'running'};
  const {dom,$}=await mount(state);
  assert.equal($('collect-link').hidden,false);
  assert.equal($('piper_left').disabled,true);
  assert.equal(dom.window.document.querySelector('[data-action="stop_collect"]').hidden,false);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  dom.window.close();
});
test('saving named tasks changes the destination and allows switching back', async () => {
  const state = fixture();
  state.collection = { editable: true, active: '当前采集', tasks: { 当前采集: './output' }, prompts: {} };
  const { dom, $, calls } = await mount(state);
  const change = () => $('task-select').dispatchEvent(new dom.window.Event('change'));
  $('task-select').value = '';
  change();
  $('task-name').value = '桌面整理';
  $('task-output').value = './output/桌面整理';
  $('task-prompt').value = '把书本和杯子分别放回原位。';
  $('task-output').dispatchEvent(new dom.window.Event('input'));
  $('launch-confirm').checked = true;
  dom.window.eval('refreshControls()');
  assert.equal(dom.window.document.querySelector('[data-action="start_collect"]').disabled, true);
  await dom.window.eval('poll()');
  assert.equal($('task-output').value, './output/桌面整理');
  await dom.window.eval('perform("save_collection_task")');
  assert.equal($('active-task').textContent, '桌面整理');
  assert.equal($('output').textContent, './output/桌面整理');
  assert.match($('active-prompt').textContent, /把书本和杯子分别放回原位/);
  assert.equal($('task-save').disabled, true);
  $('task-select').value = '当前采集';
  change();
  await dom.window.eval('perform("save_collection_task")');
  assert.equal($('output').textContent, './output');
  const actions = calls.filter(call => call.url === '/api/action').map(call => JSON.parse(call.options.body));
  assert.equal(actions[0].revision, 'version-1');
  assert.equal(actions[0].prompt, '把书本和杯子分别放回原位。');
  assert.equal(actions[1].selection, '当前采集');
  assert.equal(actions[1].revision, 'version-1-task');
  state.processes.collect = {running: true, exit_code: null, log: '/tmp/log', tail: ''};
  await dom.window.eval('poll()');
  assert.ok(['task-select', 'task-name', 'task-output', 'task-save'].every(id => $(id).disabled));
  dom.window.close();
});
test('recent save undo requires confirmation and sends the specific receipt', async () => {
  const state = fixture();
  state.processes.collect = {
    running:true, exit_code:null, log:'/tmp/log', tail:'',
    last_save:{id:'receipt-10', output:'/data/current-task'},
  };
  const {dom,$,calls} = await mount(state);
  assert.equal($('undo-last-save').hidden, false);
  dom.window.confirm = () => false;
  await dom.window.eval('perform("discard_recent_episode")');
  assert.equal(calls.filter(call => call.url === '/api/action').length, 0);
  dom.window.confirm = message => message.includes('/data/current-task');
  await dom.window.eval('perform("discard_recent_episode")');
  const payload = JSON.parse(calls.find(call => call.url === '/api/action').options.body);
  assert.equal(payload.receipt_id, 'receipt-10');
  delete state.processes.collect.last_save;
  state.last_discard = {episode:1, remaining:1};
  await dom.window.eval('poll()');
  assert.equal($('undo-last-save').hidden, true);
  assert.match($('recording-receipt').textContent, /已撤销第 1 集/);
  dom.window.close();
});
test('external config edits preserve drafts and allow explicit reload', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$}=await mount(state);
  $('arms-confirm').checked=true;
  $('piper_left').value='can1';
  state.revision='external-change'; state.bindings.piper_left='can2';
  await dom.window.eval('poll()');
  assert.match($('config-conflict').textContent,/其他程序修改/);
  assert.equal(dom.window.document.querySelector('[data-action="inspect"]').disabled,true);
  assert.equal($('save').disabled,true);
  assert.equal($('piper_left').value,'can1');
  $('reload-config').click();
  assert.equal($('piper_left').value,'can2');
  assert.equal($('config-conflict').hidden,true);
  assert.equal($('arms-confirm').checked,false);
  dom.window.close();
});
test('camera monitor follows standalone and collect lifecycles without reloading every poll', async () => {
  const state=fixture();
  const {dom,$}=await mount(state);
  assert.equal($('preview-frame').hasAttribute('src'),false);
  state.processes.preview={running:true,exit_code:null,log:'/tmp/preview',tail:''};
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').getAttribute('src'),'/monitor?source=standalone&session=%2Ftmp%2Fpreview');
  const set= $('preview-frame').setAttribute.bind($('preview-frame'));
  let changes=0;
  $('preview-frame').setAttribute=(...args)=>{changes++;set(...args);};
  await dom.window.eval('poll()');
  assert.equal(changes,0);
  state.processes.preview.log='/tmp/restarted-preview';
  await dom.window.eval('poll()');
  assert.equal(changes,1);
  assert.equal($('preview-frame').getAttribute('src'),'/monitor?source=standalone&session=%2Ftmp%2Frestarted-preview');
  state.processes.preview.running=false;
  state.processes.collect={running:true,exit_code:null,log:'/tmp/collect',tail:''};
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').getAttribute('src'),'/monitor?source=collect&session=%2Ftmp%2Fcollect');
  state.processes.collect.running=false;
  await dom.window.eval('poll()');
  assert.equal($('preview-frame').hidden,true);
  assert.equal($('preview-frame').hasAttribute('src'),false);
  dom.window.close();
});

test('preview failure remains visible after another job replaces the banner', async () => {
  const state=fixture();
  state.processes.preview={running:false,exit_code:1,log:'/tmp/preview',tail:'device busy',error:'相机被占用，请关闭其他预览'};
  const {dom,$}=await mount(state);
  assert.match($('preview-empty').textContent,/相机预览启动失败/);
  assert.match($('preview-empty').textContent,/相机被占用/);
  assert.equal($('preview-frame').hasAttribute('src'),false);
  dom.window.close();
});

test('control route labels show actual saved routes, including crossed routes', async () => {
  const state=fixture();
  state.control_routes=[{controller:'left_controller',device:'piper_right',interface:'can1'}, {controller:'right_controller',device:'piper_left',interface:'can0'}];
  const {dom,$}=await mount(state);
  assert.match($('control-routes').textContent,/左手柄 → 逻辑右臂 → can1/);
  assert.match($('control-routes').textContent,/物理左右仍需现场核对/);
  dom.window.close();
});


test('dirty bindings block all clean actions even after checking confirmations', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$,calls}=await mount(state);
  $('piper_left').value='can1'; $('piper_right').value='can0';
  $('arms-confirm').checked=true; $('launch-confirm').checked=true;
  $('arms-confirm').dispatchEvent(new dom.window.Event('change'));
  for (const action of ['inspect','activate_can','preflight','start_collect','start_preview']) {
    assert.equal(dom.window.document.querySelector(`[data-action="${action}"]`).disabled,true,action);
    await dom.window.eval(`perform("${action}")`);
  }
  assert.equal(calls.filter(c=>c.url==='/api/action').length,0);
  dom.window.close();
});

test('pristine page adopts external bindings and clears physical confirmations', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$}=await mount(state);
  $('arms-confirm').checked=true; $('launch-confirm').checked=true;
  state.revision='external'; state.bindings.piper_left='can1'; state.bindings.piper_right='can0';
  await dom.window.eval('poll()');
  assert.equal($('piper_left').value,'can1');
  assert.equal($('piper_right').value,'can0');
  assert.equal($('config-conflict').hidden,true);
  assert.equal($('arms-confirm').checked,false);
  assert.equal($('launch-confirm').checked,false);
  dom.window.close();
});

test('preview permits headset selection and stopping despite config conflicts', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$}=await mount(state);
  $('piper_left').value='can1';
  state.processes.preview={running:true,exit_code:null,log:'/tmp/p',tail:''};
  state.revision='external';
  await dom.window.eval('poll()');
  assert.equal($('piper_left').disabled,true);
  assert.equal($('vr-device').disabled,false);
  assert.equal(dom.window.document.querySelector('[data-action="stop_preview"]').disabled,false);
  dom.window.close();
});

test('request rejection survives state polling without pretending connection was lost', async () => {
  const state=fixture(); readyInventory(state);
  const {dom,$}=await mount(state);
  const fetch=dom.window.fetch;
  dom.window.fetch=(url,options)=>url==='/api/action'
    ? Promise.resolve({ok:false,json:async()=>({error:'上一项操作仍在进行'})}) : fetch(url,options);
  await dom.window.eval('perform("scan")');
  await dom.window.eval('poll()');
  assert.equal($('action-error').hidden,false);
  assert.match($('action-error').textContent,/上一项操作/);
  assert.equal($('offline').hidden,true);
  dom.window.close();
});

test('completed historical start does not repeatedly clear new launch confirmation', async () => {
  const state=fixture(); readyInventory(state);
  state.job={action:'start_collect',status:'done'};
  state.processes.collect={running:false,exit_code:0,log:'/tmp/log',tail:''};
  const {dom,$}=await mount(state);
  $('launch-confirm').checked=true;
  await dom.window.eval('poll()');
  assert.equal($('launch-confirm').checked,true);
  dom.window.close();
});

test('recording banner separates service startup from recording and accepts only current monitor messages', async () => {
  const state=fixture();
  state.episode_guide={trigger:'左 X',abort:'左 Y',hold_ms:150};
  const {dom,$,calls}=await mount(state);
  assert.match($('recording-title').textContent,/服务未启动/);
  assert.match($('recording-hint').textContent,/不必另开采集界面/);
  state.processes.collect={running:true,log:'session-a',tail:''};
  await dom.window.eval('poll()');
  assert.match($('recording-title').textContent,/等待实时录制状态/);
  const send=(overrides={}, source=$('preview-frame').contentWindow)=>dom.window.dispatchEvent(new dom.window.MessageEvent('message', {
    origin:dom.window.location.origin, source,
    data:{type:'rollio-recording-status',session:'session-a',state:'recording',title:'正在录制',hint:'正在采样',elapsed:'2.5 s',receipt:'',...overrides}
  }));
  send({session:'old-session'});
  assert.match($('recording-title').textContent,/等待实时录制状态/);
  send({},dom.window);
  assert.match($('recording-title').textContent,/等待实时录制状态/);
  send();
  assert.equal($('recording-title').textContent,'正在录制');
  assert.match($('recording-time').textContent,/2.5 s/);
  await dom.window.eval('poll()');
  assert.equal($('recording-title').textContent,'正在录制');
  const later = dom.window.Date.now() + 6000;
  dom.window.Date.now = () => later;
  dom.window.eval('renderRecording()');
  assert.match($('recording-title').textContent,/等待实时录制状态/);
  state.processes.collect.running=false;
  await dom.window.eval('poll()');
  send();
  assert.match($('recording-title').textContent,/服务未启动/);
  assert.equal(calls.filter(call=>call.url==='/api/action').length,0);
  dom.window.close();
});

test('recording rejection is visible and clears after a later successful start', async () => {
  const state=fixture(); state.processes.collect={running:true,log:'session-a',tail:'rollio: episode start blocked; recording requires fresh following permits'};
  const {dom,$}=await mount(state);
  assert.equal($('recording-warning').hidden,false);
  assert.match($('recording-warning').textContent,/没有有效的跟随许可/);
  state.processes.collect.tail+='\n[RECORDING] episode=2';
  await dom.window.eval('poll()');
  assert.equal($('recording-warning').hidden,true);
  dom.window.close();
});

test('arm mode feedback and permission are visible and cannot remain ready after expiry', async () => {
  const state=fixture();state.processes.collect={running:true,log:'teleop-test',tail:''};
  const {dom,$}=await mount(state);
  const at=dom.window.Date.now();
  dom.window.dispatchEvent(new dom.window.MessageEvent('message',{origin:dom.window.location.origin,source:$('preview-frame').contentWindow,
    data:{type:'rollio-recording-status',session:'teleop-test',state:'idle',title:'待机',hint:'',elapsed:'0.0 s',receipt:'',
      teleop:[{id:'dual',ready:true,stale:false,expiresAt:at+1500,title:'跟随许可就绪',members:['左侧 / 机械臂：CommandFollowing','右侧 / 机械臂：CommandFollowing'],hint:'可以开始',toggle:'Disabled ↔ CommandFollowing'}]}}));
  assert.match($('teleop-status').textContent,/左侧.*CommandFollowing/);
  assert.match($('teleop-status').textContent,/跟随许可就绪/);
  dom.window.Date.now=()=>at+1700;
  dom.window.eval('renderRecording()');
  assert.match($('teleop-status').textContent,/状态已过期/);
  assert.equal($('teleop-status').querySelector('section').dataset.ready,'false');
  dom.window.close();
});

test('scan with missing hardware warns clearly instead of claiming plain success', async () => {
  const state = fixture();
  state.inventory.scanned_at = '11:52:10';
  state.job = { action: 'scan', status: 'done' };
  const { dom, $ } = await mount(state);
  assert.equal($('overview').dataset.state, 'missing');
  assert.match($('overview-title').textContent, /未检测到任何必要设备/);
  assert.match($('overview-detail').textContent, /左机械臂 CAN.*右机械臂 CAN.*左腕相机.*VR 头显/);
  assert.equal($('job-banner').className, 'alert warn');
  assert.match($('job-banner').textContent, /缺少必要设备/);
  assert.match($('overview-chips').textContent, /0 \/ 2 已发现/);
  assert.match($('overview-chips').textContent, /0 \/ 3 已发现/);
  assert.equal($('piper_left-dot').classList.contains('good'), false);
  assert.equal($('piper_left-dot').classList.contains('warn'), true);
  assert.equal($('step-scan').classList.contains('done'), false);
  dom.window.close();
});

test('scan with all hardware present transitions through partial to ready', async () => {
  const state = fixture();
  readyInventory(state);
  state.job = { action: 'scan', status: 'done' };
  const { dom, $ } = await mount(state);
  assert.equal($('overview').dataset.state, 'partial');
  assert.match($('overview-title').textContent, /必要设备已全部发现/);
  assert.equal($('job-banner').className, 'alert');
  assert.match($('job-banner').textContent, /已检测到全部/);
  assert.equal($('step-scan').classList.contains('done'), true);

  state.verified = { piper_left: true, piper_right: true };
  state.vr_serial = 'headset';
  state.vr_port = true;
  await dom.window.eval('poll()');
  assert.equal($('overview').dataset.state, 'ready');
  assert.match($('overview-title').textContent, /所有必要设备已就绪/);
  assert.match($('overview-chips').textContent, /2 \/ 2 已确认/);
  assert.match($('overview-chips').textContent, /已连接/);
  dom.window.close();
});
