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
  it("waits for camera capabilities and ignores recording shortcuts",()=>{
    vi.useFakeTimers(); const {control,preview}=mount();
    fireEvent.keyDown(window,{key:'s'}); fireEvent.keyDown(window,{key:'x'});
    act(()=>vi.advanceTimersByTime(1100));
    expect(control.sockets[0].sent).toEqual([]);
    expect(preview.sockets[0].sent.every(text=>JSON.parse(text).action==='get_stream_info')).toBe(true);
    expect(screen.getByLabelText('左腕相机')).toBeTruthy();
    expect(screen.getByLabelText('右腕相机')).toBeTruthy();
    expect(screen.getByLabelText('第三视角')).toBeTruthy();
  });
  it.each([true, false])("requests 640×480 once on the preview socket (standalone=%s)", standalone => {
    vi.useFakeTimers(); const {preview, control} = mount(standalone);
    const cameras = ["wrist_left/color", "wrist_right/color", "third_person/color"].map(name => ({name}));
    const announce = (locked: boolean) => act(() => {
      preview.sockets[0].emitMessage(JSON.stringify({type:"stream_info", robots:[],
        cameras:cameras.map(camera => ({...camera, scaling_locked:locked}))}));
      vi.advanceTimersByTime(32);
    });
    const sizes = () => preview.sockets[0].sent.map(msg => JSON.parse(msg)).filter(msg => msg.action === "set_preview_size");
    announce(true); expect(sizes()).toHaveLength(0);
    announce(false); announce(false);
    expect(sizes()).toEqual([{type:"command", action:"set_preview_size",width:640,height:480}]);
    expect(control.sockets.flatMap(socket => socket.sent)).toEqual([]);
  });
  it("shows actual recording and stored broadcasts separately",()=>{
    vi.useFakeTimers(); const {control}=mount();
    act(()=>{control.sockets[0].emitMessage(JSON.stringify({type:'episode_status',state:'recording',elapsed_ms:4500,episode_count:3}));vi.advanceTimersByTime(20);});
    expect(screen.getByText('正在录制')).toBeTruthy();
    expect(screen.getByText('4.5 s')).toBeTruthy();
    act(()=>{control.sockets[0].emitMessage(JSON.stringify({type:'episode_stored',episode_index:8,dataset_episode_index:2,output_path:'/output/episode_2'}));vi.advanceTimersByTime(20);});
    expect(screen.getByText(/最近保存：第 2 集/)).toBeTruthy();
    act(()=>control.sockets[0].close());
    expect(screen.getByText('等待录制状态')).toBeTruthy();
    expect(screen.queryByText(/最近保存：第 2 集/)).toBeNull();
  });
  it("distinguishes sampling stop, save request, storage receipt and discard",()=>{
    vi.useFakeTimers(); const {control}=mount();
    const emit=(message:object)=>act(()=>{control.sockets[0].emitMessage(JSON.stringify(message));vi.advanceTimersByTime(20);});
    emit({type:'episode_status',state:'pending',elapsed_ms:2300,episode_count:1});
    expect(screen.getByText('待确认保存')).toBeTruthy();
    expect(screen.getByText(/采样已停止，尚未确认保存/)).toBeTruthy();
    emit({type:'episode_kept',episode_index:0});
    expect(screen.getByText(/已请求保存，等待存储完成/)).toBeTruthy();
    expect(screen.queryByText(/最近保存：/)).toBeNull();
    emit({type:'episode_ready',episode_index:0});
    expect(screen.getByText(/数据已整理，等待存储完成/)).toBeTruthy();
    emit({type:'episode_stored',episode_index:3,dataset_episode_index:0,output_path:'/output/episode_0'});
    expect(screen.getByText(/最近保存：第 0 集/)).toBeTruthy();
    emit({type:'episode_discarded',episode_index:1});
    expect(screen.getByText('已丢弃本条录制')).toBeTruthy();
    expect(control.sockets[0].sent).toEqual([]);
  });
  it("reconnect waits for new recording and outcome messages",()=>{
    vi.useFakeTimers(); const {control}=mount();
    act(()=>{control.sockets[0].emitMessage(JSON.stringify({type:'episode_status',state:'recording',elapsed_ms:4000,episode_count:1}));vi.advanceTimersByTime(20);});
    expect(screen.getByText('正在录制')).toBeTruthy();
    act(()=>control.sockets[0].close());
    act(()=>vi.advanceTimersByTime(5000));
    act(()=>control.sockets[control.sockets.length-1].open());
    expect(screen.queryByText('正在录制')).toBeNull();
    expect(screen.getByText('等待录制状态')).toBeTruthy();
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
