import { render, screen } from "@testing-library/react";
import { describe, expect, it } from "vitest";
import { CollectHud } from "./CollectHud";
import { RecordingStatus } from "./RecordingStatus";

describe('prominent recording status', () => {
  it('shows live start, sampling end and real storage result without treating idle as saved', () => {
    const episode = {type:'episode_status' as const, state:'idle' as const, elapsed_ms:0, episode_count:0};
    const view=render(<RecordingStatus connected episode={episode} lifecycle={null} />);
    expect(screen.getByText('待机 · 尚未开始录制')).toBeTruthy();
    view.rerender(<RecordingStatus connected episode={{...episode,state:'recording',elapsed_ms:1200}} lifecycle={null} />);
    expect(screen.getByText('正在录制').closest('section')?.className).toContain('recording-status--recording');
    expect(screen.getByText('1.2 s')).toBeTruthy();
    view.rerender(<RecordingStatus connected episode={{...episode,state:'pending'}} lifecycle={null} />);
    expect(screen.getByText('待确认保存')).toBeTruthy();
    view.rerender(<RecordingStatus connected episode={episode} lifecycle={{type:'episode_kept',episode_index:0}} />);
    expect(screen.getByText(/已请求保存，等待存储完成/)).toBeTruthy();
    view.rerender(<RecordingStatus connected episode={episode} lifecycle={{type:'episode_stored',episode_index:8,dataset_episode_index:0,output_path:'/data/ep0'}} />);
    expect(screen.getByText(/最近保存：第 0 集 · \/data\/ep0/)).toBeTruthy();
    view.rerender(<RecordingStatus connected={false} episode={{...episode,state:'recording'}} lifecycle={{type:'episode_stored',episode_index:0,output_path:'/data/ep0'}} />);
    expect(screen.getByText('等待录制状态')).toBeTruthy();
    expect(screen.queryByText('正在录制')).toBeNull();
    expect(screen.queryByText(/最近保存/)).toBeNull();
  });

  it("shows the saved filename and leaves discarded attempts unnumbered", () => {
    const props = {
      connected: true,
      episode: { type: "episode_status", state: "idle", elapsed_ms: 0, episode_count: 5 } as const,
      teleopStatus: [],
      keyBindings: { triggerKey: "x", abortKey: "y" },
    };
    const view = render(<CollectHud {...props} lifecycle={{ type: "episode_discarded", episode_index: 7 }} />);
    expect(screen.getByText(/已丢弃本条录制 · 下一条仍为 episode_000005/)).toBeTruthy();
    expect(screen.getByText("下一条 episode_000005")).toBeTruthy();
    expect(screen.queryByText(/episode_00000[78]/)).toBeNull();
    view.rerender(<CollectHud {...props} episode={{ type: "episode_status", state: "recording", elapsed_ms: 800, episode_count: 5 }} lifecycle={{ type: "episode_discarded", episode_index: 7 }} />);
    expect(screen.getByText("当前 episode_000005")).toBeTruthy();
    view.rerender(<CollectHud {...props} lifecycle={{ type: "episode_undone", dataset_episode_index: 4 }} />);
    expect(screen.getByText("已撤销 episode_000004 · 下一条仍为 episode_000004")).toBeTruthy();
    view.rerender(<CollectHud {...props} lifecycle={{ type: "episode_stored", episode_index: 8, dataset_episode_index: 4, output_path: "/data" }} />);
    expect(screen.getByText("已保存 episode_000004")).toBeTruthy();
    expect(screen.queryByText(/episode_00000[78]/)).toBeNull();
    view.rerender(<CollectHud {...props} lifecycle={{ type: "episode_stored", episode_index: 8, output_path: "/data" }} />);
    expect(screen.getByText("已保存")).toBeTruthy();
    expect(screen.queryByText(/episode_000008/)).toBeNull();
  });
});
