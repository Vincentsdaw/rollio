import { render, screen, act, fireEvent } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import App from "./App";
import { createFakeWebSocketFactory } from "./test/fake-websocket";

function setViewport(width: number, height: number) {
  Object.defineProperty(window, "innerWidth", {
    configurable: true,
    writable: true,
    value: width,
  });
  Object.defineProperty(window, "innerHeight", {
    configurable: true,
    writable: true,
    value: height,
  });
}

function runtimeConfigStub() {
  return {
    appMode: "collect" as const,
    controlWebsocketUrl: "ws://127.0.0.1:9091",
    previewWebsocketUrl: "ws://127.0.0.1:19090",
    episodeKeyBindings: {
      triggerKey: "s",
      abortKey: "x",
    },
  };
}

describe("App", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("switches between wide and narrow layouts", () => {
    setViewport(1300, 900);
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();
    const { container } = render(
      <App
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    expect(container.querySelector(".camera-layout--wide")).not.toBeNull();

    act(() => {
      setViewport(900, 900);
      window.dispatchEvent(new Event("resize"));
    });

    expect(container.querySelector(".camera-layout--narrow")).not.toBeNull();
  });

  it("episode keys go through the control socket and preview size goes through the preview socket", async () => {
    vi.useFakeTimers();
    setViewport(1300, 900);
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <App
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      preview.sockets[0].open();
      control.sockets[0].open();
      await Promise.resolve();
      await vi.advanceTimersByTimeAsync(1);
    });

    expect(preview.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "get_stream_info" }),
    );
    expect(control.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "episode_extra_params_get" }),
    );
    expect(control.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "dataloop_config_get" }),
    );
    expect(
      preview.sockets[0].sent.some((message) => {
        const parsed = JSON.parse(message) as {
          type: string;
          action: string;
          width?: number;
          height?: number;
        };
        return (
          parsed.type === "command" &&
          parsed.action === "set_preview_size" &&
          typeof parsed.width === "number" &&
          parsed.width > 0 &&
          typeof parsed.height === "number" &&
          parsed.height > 0
        );
      }),
    ).toBe(true);

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "d" }));
    });
    expect(screen.getByText(/Debug \(press d to hide\)/)).toBeTruthy();

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "s" }));
    });
    expect(control.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "episode_trigger" }),
    );
    // Preview socket must not see episode commands.
    expect(
      preview.sockets[0].sent.find((message) =>
        message.includes("episode_trigger"),
      ),
    ).toBeUndefined();
  });

  it("edits episode metadata and blocks start while edits are unapplied", async () => {
    vi.useFakeTimers();
    setViewport(1300, 900);
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <App
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify({
          ok: true,
          type: "episode_extra_params_state",
          revision: 0,
          params: {},
          persisted: true,
        }),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(
      screen.getByText(
        "No additional episode metadata configured; collection can start without it.",
      ),
    ).toBeTruthy();
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "s" }));
    });
    const sentTriggerCount = () =>
      control.sockets[0].sent.filter((message) =>
        message.includes("episode_trigger"),
      ).length;
    expect(sentTriggerCount()).toBe(1);

    const editor = screen.getByLabelText("Episode metadata JSON");
    fireEvent.change(editor, {
      target: { value: "{\n  \"person_id\": 1\n}\n" },
    });

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "s" }));
    });
    expect(sentTriggerCount()).toBe(1);

    fireEvent.click(screen.getByText("Apply"));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)).find((message) => {
        return message.action === "episode_extra_params_replace";
      }),
    ).toEqual({
      type: "command",
      action: "episode_extra_params_replace",
      base_revision: 0,
      params: { person_id: 1 },
    });
  });

  it("hides dataloop panel for local storage and edits it when enabled", async () => {
    vi.useFakeTimers();
    setViewport(1300, 900);
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <App
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify({
          type: "dataloop_config_state",
          enabled: false,
          revision: 0,
          host: "",
          project_id: "",
          access_key_present: false,
          access_key_hint: null,
          network_status: "disabled",
          auth_status: "disabled",
          persisted: false,
        }),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(screen.queryByLabelText("Dataloop host")).toBeNull();

    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify({
          type: "dataloop_config_state",
          enabled: true,
          revision: 0,
          host: "https://dl.example",
          project_id: "p1",
          access_key_present: true,
          access_key_hint: "****1234",
          network_status: "ok",
          auth_status: "failed",
          persisted: true,
        }),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    expect((screen.getByLabelText("Dataloop host") as HTMLInputElement).value).toBe(
      "https://dl.example",
    );
    expect(
      (screen.getByLabelText("Dataloop project ID") as HTMLInputElement).value,
    ).toBe("p1");
    expect(
      (screen.getByLabelText("Dataloop access key") as HTMLInputElement).getAttribute(
        "placeholder",
      ),
    ).toBe("****1234");

    // Drive the FSM into Pending so the trigger key maps to "keep"
    // semantically; the dataloop guard must block the keystroke.
    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_status",
          state: "pending",
          episode_count: 0,
          elapsed_ms: 0,
        }),
      );
      await vi.advanceTimersByTimeAsync(16);
    });
    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "s" }));
    });
    expect(
      control.sockets[0].sent.find((message) => message.includes("episode_trigger")),
    ).toBeUndefined();

    fireEvent.click(screen.getByText("Check"));
    expect(control.sockets[0].sent.map((message) => JSON.parse(message))).toContainEqual({
      type: "command",
      action: "dataloop_config_check",
    });

    fireEvent.change(screen.getByLabelText("Dataloop host"), {
      target: { value: "https://dl2.example" },
    });
    fireEvent.change(screen.getByLabelText("Dataloop project ID"), {
      target: { value: "p2" },
    });
    fireEvent.change(screen.getByLabelText("Dataloop access key"), {
      target: { value: "new-secret" },
    });
    fireEvent.click(screen.getByText("Check"));
    const draftCheckMessages = control.sockets[0].sent.map((message) =>
      JSON.parse(message),
    );
    expect(draftCheckMessages[draftCheckMessages.length - 1]).toEqual({
      type: "command",
      action: "dataloop_config_check",
      host: "https://dl2.example",
      project_id: "p2",
      access_key: "new-secret",
    });
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)).find((message) => {
        return message.action === "dataloop_config_replace";
      }),
    ).toBeUndefined();

    fireEvent.click(screen.getAllByText("Apply")[1]);
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)).find((message) => {
        return message.action === "dataloop_config_replace";
      }),
    ).toEqual({
      type: "command",
      action: "dataloop_config_replace",
      base_revision: 0,
      host: "https://dl2.example",
      project_id: "p2",
      access_key: "new-secret",
    });

    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify({
          type: "dataloop_config_state",
          enabled: true,
          revision: 1,
          host: "https://dl2.example",
          project_id: "p2",
          access_key_present: true,
          access_key_hint: "****cret",
          network_status: "ok",
          auth_status: "ok",
          persisted: true,
        }),
      );
      await vi.advanceTimersByTimeAsync(16);
    });
    const afterApplyMessages = control.sockets[0].sent.map((message) =>
      JSON.parse(message),
    );
    expect(afterApplyMessages[afterApplyMessages.length - 1]).toEqual({
      type: "command",
      action: "dataloop_config_check",
    });

    act(() => {
      window.dispatchEvent(new KeyboardEvent("keydown", { key: "s" }));
    });
    expect(control.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "episode_trigger" }),
    );
  });
});
