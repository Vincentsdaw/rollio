import { act, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import { MonitorApp } from "./MonitorApp";
import { createFakeWebSocketFactory } from "./test/fake-websocket";

const config = { appMode: "collect" as const, controlWebsocketUrl: "ws://localhost/control", previewWebsocketUrl: "ws://localhost/preview", episodeKeyBindings: {triggerKey:"s",abortKey:"x"} };
function mount(standalone = false) {
  const control = createFakeWebSocketFactory();
  const preview = createFakeWebSocketFactory();
  const revoke = vi.fn();
  const view = render(<MonitorApp runtimeConfig={config} standalone={standalone}
    controlSocketOptions={{websocketFactory:control.factory}}
    previewSocketOptions={{websocketFactory:preview.factory,objectUrlFactory:()=>"blob:test",revokeObjectUrl:revoke}} />);
  act(() => { control.sockets.forEach(s=>s.open()); preview.sockets.forEach(s=>s.open()); });
  return { control, preview, revoke, ...view };
}
function jpeg(name = "wrist_left/color") {
  const bytes = new TextEncoder().encode(name);
  const data = new ArrayBuffer(3 + bytes.length + 24 + 4);
  const view = new DataView(data);
  view.setUint8(0,1); view.setUint16(1,bytes.length,true);
  new Uint8Array(data,3,bytes.length).set(bytes);
  const offset=3+bytes.length;
  view.setBigUint64(offset,BigInt(Date.now())*1000n,true);
  view.setBigUint64(offset+8,1n,true);
  view.setUint32(offset+16,320,true); view.setUint32(offset+20,240,true);
  new Uint8Array(data,offset+24).set([255,216,255,217]);
  return data;
}
describe("read-only console camera monitor",()=>{
  afterEach(()=>vi.useRealTimers());
  it("never sends collection commands or preview resize requests, including keyboard shortcuts",()=>{
    vi.useFakeTimers(); const {control,preview}=mount();
    fireEvent.keyDown(window,{key:'s'}); fireEvent.keyDown(window,{key:'x'});
    act(()=>vi.advanceTimersByTime(1100));
    expect(control.sockets[0].sent).toEqual([]);
    expect(preview.sockets[0].sent.every(text=>JSON.parse(text).action==='get_stream_info')).toBe(true);
    expect(screen.getByLabelText('左腕相机')).toBeTruthy();
    expect(screen.getByLabelText('右腕相机')).toBeTruthy();
    expect(screen.getByLabelText('第三视角')).toBeTruthy();
  });
  it("shows actual recording and stored broadcasts separately",()=>{
    vi.useFakeTimers(); const {control}=mount();
    act(()=>{control.sockets[0].emitMessage(JSON.stringify({type:'episode_status',state:'recording',elapsed_ms:4500,episode_count:3}));vi.advanceTimersByTime(20);});
    expect(screen.getByText('正在录制')).toBeTruthy();
    expect(screen.getByText('4.5 s')).toBeTruthy();
    act(()=>{control.sockets[0].emitMessage(JSON.stringify({type:'episode_stored',episode_index:2,output_path:'/output/episode_2'}));vi.advanceTimersByTime(20);});
    expect(screen.getByText(/最近保存：第 2 集/)).toBeTruthy();
    act(()=>control.sockets[0].close());
    expect(screen.getByText('等待录制状态')).toBeTruthy();
    expect(screen.queryByText(/最近保存：第 2 集/)).toBeNull();
  });
  it("pausing tears down preview socket without interrupting collection status",()=>{
    const {control,preview}=mount();
    fireEvent.click(screen.getByText('暂停画面'));
    expect(preview.sockets[0].readyState).toBe(3);
    expect(control.sockets[0].readyState).toBe(1);
    expect(control.sockets[0].sent).toEqual([]);
    fireEvent.click(screen.getByText('恢复画面'));
    expect(preview.sockets).toHaveLength(2);
  });
  it("standalone preview never connects the recording control socket",()=>{
    const {control}=mount(true);
    expect(control.sockets).toHaveLength(0);
    expect(screen.getByText('仅预览 · 不录制')).toBeTruthy();
  });
  it("hides a frozen image after two seconds instead of presenting it as live",async ()=>{
    vi.useFakeTimers(); const {preview}=mount();
    await act(async()=>{preview.sockets[0].emitMessage(jpeg());});
    act(()=>vi.advanceTimersByTime(20));
    expect(screen.getByAltText('左腕相机 preview')).toBeTruthy();
    act(()=>vi.advanceTimersByTime(3000));
    expect(screen.queryByAltText('左腕相机 preview')).toBeNull();
    expect(screen.getByText('画面已中断 · 等待新帧')).toBeTruthy();
  });
  it("hidden document closes preview and resumes when visible",()=>{
    const {preview}=mount();
    const visibility=vi.spyOn(document,'visibilityState','get').mockReturnValue('hidden');
    fireEvent(document,new Event('visibilitychange'));
    expect(preview.sockets[0].readyState).toBe(3);
    visibility.mockReturnValue('visible');
    fireEvent(document,new Event('visibilitychange'));
    expect(preview.sockets).toHaveLength(2);
  });
});
