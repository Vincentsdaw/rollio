import { describe, expect, it } from "vitest";
import { teleopReadiness, teleopSummary } from "./teleop-status";
import { parseJsonMessage, type TeleopStatusMessage } from "./protocol";
const now = Date.now();
const group: TeleopStatusMessage = {type:"teleop_status", group_id:"dual", timestamp_us:now*1000,
  phase:"stable", target_mode:"command-following", members:[{id:"piper_left/arm",mode:"command-following"},{id:"piper_right/arm",mode:"command-following"}],
  following_permitted:true, can_toggle:true, toggle_disabled_following:true, blockers:[]};
describe('teleop state and recording readiness',()=>{
  it('requires actual following permission, all member feedback and a fresh snapshot',()=>{
    expect(teleopSummary([group],true,now)[0].ready).toBe(true);
    expect(teleopSummary([{...group,following_permitted:false}],true,now)[0].ready).toBe(false);
    expect(teleopSummary([{...group,members:[{id:'piper_left/arm',mode:null}]}],true,now)[0].ready).toBe(false);
    expect(teleopSummary([group],true,now+1600)[0].stale).toBe(true);
    expect(teleopSummary([group],false,now)[0].ready).toBe(false);
    expect(teleopSummary([],true,now)[0].title).toContain('未知');
  });
  it('shows switching and Disabled distinctly from free drive',()=>{
    const display=teleopSummary([{...group,phase:'switching',following_permitted:false,members:[{id:'piper_left/arm',mode:'disabled'}],blockers:['mode_switch_in_progress']}],true,now)[0];
    expect(display.title).toContain('正在切换');
    expect(display.members[0]).toContain('Disabled · 失能');
    expect(display.toggle).toContain('不使用重力补偿');
    expect(display.ready).toBe(false);
  });
  it('rejects malformed telemetry instead of inventing readiness',()=>{
    expect(parseJsonMessage(JSON.stringify(group))).toEqual(group);
    for(const patch of [{following_permitted:'yes'},{timestamp_us:0},{members:[null]},{members:[{id:'arm',mode:'imagined'}]},{phase:'anything'}]) {
      expect(parseJsonMessage(JSON.stringify({...group,...patch}))).toBeNull();
    }
  });
  it('computes plain-language readiness across ready, blocked, switching, stale, unknown, and mixed sides',()=>{
    expect(teleopReadiness([], true, now)).toEqual({level: 'unknown', label: '机械臂状态未知', sides: [], canToggle: false});
    expect(teleopReadiness([group], false, now)).toEqual({level: 'unknown', label: '机械臂状态未知', sides: [], canToggle: false});

    const dualGroup: TeleopStatusMessage = {
      ...group,
      members: [
        {id: 'piper_left/arm', mode: 'command-following'},
        {id: 'piper_left/gripper', mode: 'command-following'},
        {id: 'piper_right/arm', mode: 'command-following'},
        {id: 'piper_right/gripper', mode: 'command-following'},
      ],
    };
    expect(teleopReadiness([dualGroup], true, now)).toEqual({
      level: 'ready',
      label: '可以录制',
      sides: [
        {side: '左侧', ok: true, text: '跟随中'},
        {side: '右侧', ok: true, text: '跟随中'},
      ],
      canToggle: true,
    });

    const blocked = teleopReadiness([{
      ...dualGroup,
      following_permitted: false,
      members: [
        {id: 'piper_left/arm', mode: 'disabled'},
        {id: 'piper_left/gripper', mode: 'command-following'},
        {id: 'piper_right/arm', mode: 'disabled'},
        {id: 'piper_right/gripper', mode: 'disabled'},
      ],
      blockers: ['not_command_following'],
    }], true, now);
    expect(blocked.level).toBe('blocked');
    expect(blocked.label).toBe('未就绪 · 机械臂未进入跟随');
    expect(blocked.sides).toEqual([
      {side: '左侧', ok: false, text: '臂未使能 · 夹爪跟随中'},
      {side: '右侧', ok: false, text: '未使能'},
    ]);

    expect(teleopReadiness([{...dualGroup, phase: 'switching', following_permitted: false}], true, now).level).toBe('switching');

    const stale = teleopReadiness([dualGroup], true, now + 1600);
    expect(stale.level).toBe('stale');
    expect(stale.label).toBe('机械臂状态超时');
    expect(stale.canToggle).toBe(false);
    expect(stale.sides.every(s => s.text === '反馈超时' && !s.ok)).toBe(true);
  });
});
