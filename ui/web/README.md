# Rollio web UI

**Browser SPA** served by [`rollio-web-gateway`](../../web-gateway/README.md) during
`rollio setup` and `rollio collect`. Connects to control and preview WebSockets
(proxied at `/ws/control` and `/ws/preview`).

## Role in the framework

| Mode | UI purpose |
| --- | --- |
| **Setup** | Device discovery, channel tuning, teleop pairings, save config |
| **Collect** | Live preview, episode trigger/abort, status bar |

Wire protocol: [`docs/design/websocket-protocol.md`](../../docs/design/websocket-protocol.md).

Build: `./build.py build --lang ui` (bundles into `ui/web/dist/`).

## Configuration

UI behavior is driven by project `[ui]` — keys forwarded to the browser via
`/api/runtime-config`:

```toml
[ui]
http_host = "0.0.0.0"            # default — web gateway bind address
http_port = 3000                 # default
trigger_key = "s"                # default — single press, episode Trigger
abort_key = "x"                  # default — double press, episode Abort
# control_websocket_url — set by controller at spawn
# preview_websocket_url — set by controller at spawn
```

## Development

```bash
cd ui/web
npm ci
npm run dev      # hot reload against a running rollio setup/collect stack
npm test
```

## See also

- [`rollio-web-gateway`](../../web-gateway/README.md), [`rollio-control-server`](../../control-server/README.md).
