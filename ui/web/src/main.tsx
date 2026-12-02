import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import App from "./App";
import { MonitorApp } from "./MonitorApp";
import "./monitor.css";
import { SetupApp } from "./SetupApp";
import "./index.css";
import { loadRuntimeConfig } from "./lib/runtime-config";

const root = createRoot(document.getElementById("root")!);

function renderStatus(message: string, detail?: string) {
  root.render(
    <StrictMode>
      <div className="bootstrap-screen">
        <div className="bootstrap-screen__title">{message}</div>
        {detail ? <div className="bootstrap-screen__detail">{detail}</div> : null}
      </div>
    </StrictMode>,
  );
}

async function bootstrap() {
  renderStatus("Loading Rollio UI...");

  try {
    const isMonitor = window.location.pathname === "/monitor";
    const standalone = new URLSearchParams(window.location.search).get("source") === "standalone";
    if (isMonitor) document.body.classList.add("monitor-page");
    const runtimeConfig = await loadRuntimeConfig(fetch, window.location,
      isMonitor ? `/api/monitor-config?source=${standalone ? "standalone" : "collect"}` : "/api/runtime-config");
    root.render(
      <StrictMode>
        {isMonitor ? (
          <MonitorApp runtimeConfig={runtimeConfig} standalone={standalone} />
        ) : runtimeConfig.appMode === "setup" ? (
          <SetupApp runtimeConfig={runtimeConfig} />
        ) : (
          <App runtimeConfig={runtimeConfig} />
        )}
      </StrictMode>,
    );
  } catch (error) {
    renderStatus(
      "Failed to start Rollio UI",
      error instanceof Error ? error.message : String(error),
    );
  }
}

void bootstrap();
