import { render, screen, act } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import { TeleopStatusPanel } from "./TeleopStatusPanel";
import type { TeleopStatusMessage } from "../lib/protocol";
describe('live mode status',()=>{
  afterEach(()=>vi.useRealTimers());
  it('expires a formerly ready group even when the socket remains connected',()=>{
    vi.useFakeTimers();
    const group:TeleopStatusMessage={type:'teleop_status',group_id:'dual',timestamp_us:Date.now()*1000,phase:'stable',target_mode:'command-following',members:[{id:'piper_left/arm',mode:'command-following'},{id:'piper_right/arm',mode:'command-following'}],following_permitted:true,can_toggle:true,toggle_disabled_following:true,blockers:[]};
    const view=render(<TeleopStatusPanel groups={[group]} connected />);
    expect(screen.getByText(/跟随许可就绪/)).toBeTruthy();
    act(()=>vi.advanceTimersByTime(1750));
    expect(screen.getByText(/状态已过期/)).toBeTruthy();
    expect(screen.queryByText(/跟随许可就绪/)).toBeNull();
    view.rerender(<TeleopStatusPanel groups={[{...group,timestamp_us:Date.now()*1000,phase:'switching',following_permitted:false,target_mode:'disabled',blockers:['mode_switch_in_progress']}]} connected />);
    expect(screen.getByText(/正在切换到 Disabled/)).toBeTruthy();
  });
});
