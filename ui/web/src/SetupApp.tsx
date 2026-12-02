import { useCallback, useMemo, useState } from "react";
import { CameraGrid } from "./components/CameraGrid";
import { InfoPanel } from "./components/InfoPanel";
import { RobotStatePanel } from "./components/RobotStatePanel";
import { SensorImuPanel } from "./components/SensorImuPanel";
import { TactileHeatmapPanel } from "./components/TactileHeatmapPanel";
import { TitleBar } from "./components/TitleBar";
import { resolveCameraNames } from "./lib/camera-layout";
import {
  encodeSetupCommand,
  type CommandMessage,
  type SetupAvailableDevice,
  type SetupChannelPairing,
  type SetupStateMessage,
  type StreamInfoMessage,
} from "./lib/protocol";
import type { UiRuntimeConfig } from "./lib/runtime-config";
import {
  sharedTactileScaleMax,
  useControlSocket,
  usePreviewSocket,
  type AggregatedRobotChannel,
  type AggregatedSensorChannel,
  type CameraFrame,
  type UseControlSocketOptions,
  type UsePreviewSocketOptions,
} from "./lib/websocket";
import {
  buildSettingsFields,
  buildStateRows,
  buildSubpanelFields,
  configuredChannelSummary,
  cameraCoraChannelKindLabel,
  coraChannelRoleLabel,
  coraChannelTopic,
  deviceConfigurationSummary,
  deviceIdentityKey,
  deviceRowChannelName,
  deviceRowLabel,
  isCameraCoraDevice,
  isRelayCoraDevice,
  eligibleFollowerOptions,
  eligibleLeaderOptions,
  enabledCameraNames,
  enabledChannelIdentityKeys,
  formatPairEndpointLabel,
  POLICY_OPTIONS,
  primaryChannel,
  storageSummary,
  visibleSetupSteps,
  type PairChannelOption,
  type PairPolicy,
  type SetupAction,
  type SetupField,
  type SetupStep,
} from "./lib/setup-helpers";

type SetupFields = Partial<
  Pick<CommandMessage, "name" | "index" | "delta" | "value" | "field">
>;

type SendSetup = (action: SetupAction, fields?: SetupFields) => void;

type SetupAppProps = {
  runtimeConfig: UiRuntimeConfig;
  controlSocketOptions?: UseControlSocketOptions;
  previewSocketOptions?: UsePreviewSocketOptions;
};

const STEP_LABELS: Record<SetupStep, string> = {
  devices: "Devices",
  cora: "Cora",
  pairing: "Pairing",
  states: "States",
  storage: "Settings",
  preview: "Overview",
};

export function SetupApp({
  runtimeConfig,
  controlSocketOptions,
  previewSocketOptions,
}: SetupAppProps) {
  const {
    connected: controlConnected,
    send: sendControl,
    setupState,
  } = useControlSocket(runtimeConfig.controlWebsocketUrl, {
    ...(controlSocketOptions ?? {}),
    mode: "setup",
  });
  const previewActive =
    setupState?.step === "preview" ||
    (setupState?.step === "devices" && setupState.identify_device != null);
  const {
    frames,
    robotChannels,
    sensorChannels,
    streamInfo,
    connected: previewConnected,
  } = usePreviewSocket(runtimeConfig.previewWebsocketUrl, {
    ...(previewSocketOptions ?? {}),
    active: previewActive,
  });

  const sendSetup = useCallback<SendSetup>(
    (action, fields = {}) => {
      sendControl(encodeSetupCommand(action, fields));
    },
    [sendControl],
  );

  const selectedDeviceKeys = useMemo(
    () => new Set(enabledChannelIdentityKeys(setupState?.config.devices ?? [])),
    [setupState?.config.devices],
  );
  const visibleSteps = setupState
    ? visibleSetupSteps(setupState.config.mode)
    : visibleSetupSteps("teleop");

  return (
    <div className="app-shell setup-shell">
      <TitleBar
        mode="Setup"
        wizardStep={{
          current: setupState?.step_index ?? 1,
          total: setupState?.total_steps ?? visibleSteps.length,
          name: setupState?.step_name ?? "Waiting",
        }}
      />

      <header className="setup-chrome">
        <div className="setup-chrome__main">
          <div className="setup-chrome__title">Rollio setup</div>
          <div className="setup-chrome__meta">
            <span>
              Control: {controlConnected ? "connected" : "disconnected"}
            </span>
            <span>Status: {setupState?.status ?? "waiting"}</span>
            <span>Output: {setupState?.output_path ?? "config.toml"}</span>
          </div>
        </div>
        <div className="setup-chrome__actions">
          <button
            className="setup-button"
            type="button"
            disabled={!setupState || setupState.step_index <= 1}
            onClick={() => sendSetup("setup_prev_step")}
          >
            Previous
          </button>
          <button
            className="setup-button"
            type="button"
            disabled={
              !setupState || setupState.step_index >= setupState.total_steps
            }
            onClick={() => sendSetup("setup_next_step")}
          >
            Next
          </button>
          {setupState?.step === "preview" ? (
            <button
              className="setup-button setup-button--primary"
              type="button"
              onClick={() => sendSetup("setup_save")}
            >
              Save
            </button>
          ) : null}
          <button
            className="setup-button setup-button--danger"
            type="button"
            onClick={() => sendSetup("setup_cancel")}
          >
            Cancel
          </button>
        </div>
      </header>

      {setupState ? (
        <StepTabs
          currentStep={setupState.step}
          steps={visibleSteps}
          sendSetup={sendSetup}
        />
      ) : null}

      <SetupAlerts setupState={setupState} />

      <div className="setup-layout">
        <main className="setup-main">
          {setupState ? (
            <SetupStepContent
              setupState={setupState}
              selectedDeviceKeys={selectedDeviceKeys}
              sendSetup={sendSetup}
            />
          ) : (
            <WaitingPanel connected={controlConnected} />
          )}
        </main>

        <SetupSidebar
          setupState={setupState}
          previewActive={previewActive}
          previewConnected={previewConnected}
          frames={frames}
          robotChannels={robotChannels}
          sensorChannels={sensorChannels}
          streamInfo={streamInfo}
          sendSetup={sendSetup}
        />
      </div>
    </div>
  );
}

function StepTabs({
  steps,
  currentStep,
  sendSetup,
}: {
  steps: SetupStep[];
  currentStep: SetupStep;
  sendSetup: SendSetup;
}) {
  return (
    <nav className="setup-tabs" aria-label="Setup steps">
      {steps.map((step, index) => (
        <button
          key={step}
          className={`setup-tab${step === currentStep ? " setup-tab--active" : ""}`}
          type="button"
          onClick={() => sendSetup("setup_jump_step", { value: step })}
          aria-current={step === currentStep ? "step" : undefined}
        >
          <span className="setup-tab__index">{index + 1}</span>
          <span>{STEP_LABELS[step]}</span>
        </button>
      ))}
    </nav>
  );
}

function SetupAlerts({ setupState }: { setupState: SetupStateMessage | null }) {
  if (!setupState) {
    return null;
  }
  return (
    <div className="setup-alerts" aria-live="polite">
      {setupState.message ? (
        <div className={`setup-alert setup-alert--${setupState.status}`}>
          {setupState.message}
        </div>
      ) : null}
      {setupState.warnings.map((warning, index) => (
        <div
          className="setup-alert setup-alert--warning"
          key={`${warning}:${index}`}
        >
          {warning}
        </div>
      ))}
    </div>
  );
}

function WaitingPanel({ connected }: { connected: boolean }) {
  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Waiting for setup state</h2>
          <p>
            Control socket is {connected ? "connected" : "disconnected"}. The
            controller will publish the first state after setup IPC is ready.
          </p>
        </div>
      </header>
    </section>
  );
}

function SetupStepContent({
  setupState,
  selectedDeviceKeys,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  selectedDeviceKeys: Set<string>;
  sendSetup: SendSetup;
}) {
  switch (setupState.step) {
    case "devices":
      return (
        <DevicesStep
          setupState={setupState}
          selectedDeviceKeys={selectedDeviceKeys}
          sendSetup={sendSetup}
        />
      );
    case "cora":
      return (
        <CoraStep
          setupState={setupState}
          selectedDeviceKeys={selectedDeviceKeys}
          sendSetup={sendSetup}
        />
      );
    case "states":
      return <StatesStep setupState={setupState} sendSetup={sendSetup} />;
    case "pairing":
      return <PairingStep setupState={setupState} sendSetup={sendSetup} />;
    case "storage":
      return <SettingsStep setupState={setupState} sendSetup={sendSetup} />;
    case "preview":
      return <OverviewStep setupState={setupState} sendSetup={sendSetup} />;
  }
}

function DevicesStep({
  setupState,
  selectedDeviceKeys,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  selectedDeviceKeys: Set<string>;
  sendSetup: SendSetup;
}) {
  // Relay-based cora devices (imu/tactile/gripper/button/metadata) are
  // configured on the dedicated Cora step; keep them out of this table.
  // camera-cora keeps its own DDS participant and stays here.
  const devices = setupState.available_devices.filter(
    (device) => !isRelayCoraDevice(device.driver),
  );
  const firstRowByPhysicalDevice = new Set<string>();
  const seenPhysicalDevices = new Set<string>();
  for (const device of devices) {
    const physicalKey = `${device.driver}|${device.id}`;
    if (!seenPhysicalDevices.has(physicalKey)) {
      seenPhysicalDevices.add(physicalKey);
      firstRowByPhysicalDevice.add(device.name);
    }
  }
  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Devices</h2>
          <p>Select channels, name physical devices, and tune per-channel settings.</p>
        </div>
        <div className="setup-section__actions">
          <button
            className="setup-button"
            type="button"
            onClick={() => sendSetup("setup_add_pseudo_camera")}
          >
            Add camera
          </button>
          <button
            className="setup-button"
            type="button"
            onClick={() => sendSetup("setup_add_pseudo_robot")}
          >
            Add robot
          </button>
          <button
            className="setup-button"
            type="button"
            onClick={() => sendSetup("setup_add_command_device")}
          >
            Add command
          </button>
        </div>
      </header>

      {devices.length === 0 ? (
        <div className="setup-empty">No devices discovered yet.</div>
      ) : (
        <div className="setup-table-wrap">
          <table className="setup-table">
            <thead>
              <tr>
                <th>Use</th>
                <th>Device</th>
                <th>Channel</th>
                <th>Device name</th>
                <th>Current config</th>
                <th>Actions</th>
              </tr>
            </thead>
            <tbody>
              {devices.map((device) => {
                const selected = selectedDeviceKeys.has(
                  deviceIdentityKey(device.current),
                );
                const identifying = setupState.identify_device === device.name;
                const cycleAction =
                  device.device_type === "camera"
                    ? "setup_cycle_camera_profile"
                    : device.device_type === "robot"
                      ? "setup_cycle_robot_mode"
                      : null;
                const physicalSelected = devices.some(
                  (candidate) =>
                    candidate.driver === device.driver &&
                    candidate.id === device.id &&
                    selectedDeviceKeys.has(deviceIdentityKey(candidate.current)),
                );
                return (
                  <tr
                    key={device.name}
                    className={
                      selected ? "setup-table__row--selected" : undefined
                    }
                  >
                    <td>
                      <input
                        aria-label={`Use ${deviceRowLabel(device)}`}
                        type="checkbox"
                        checked={selected}
                        onChange={() =>
                          sendSetup("setup_toggle_device", {
                            name: device.name,
                          })
                        }
                      />
                    </td>
                    <td>
                      <div className="setup-device">
                        <span className="setup-device__name">
                          {deviceRowLabel(device)}
                        </span>
                        <span className="setup-device__meta">
                          {device.device_type} | {device.driver} | {device.id}
                        </span>
                      </div>
                    </td>
                    <td>{configuredChannelSummary(device.current)}</td>
                    <td className="setup-table__input-cell">
                      {firstRowByPhysicalDevice.has(device.name) ? (
                        <EditableTextField
                          ariaLabel={`Device name for ${deviceRowLabel(device)} (${device.id})`}
                          value={device.current.name}
                          disabled={!physicalSelected}
                          onCommit={(value) =>
                            sendSetup("setup_set_device_identity", {
                              name: device.name,
                              value,
                            })
                          }
                        />
                      ) : (
                        <span className="setup-muted">{device.current.name}</span>
                      )}
                    </td>
                    <td>{deviceConfigurationSummary(device)}</td>
                    <td>
                      <div className="setup-row-actions">
                        {cycleAction ? (
                          <CycleButtons
                            disabled={!selected}
                            onPrev={() =>
                              sendSetup(cycleAction, {
                                name: device.name,
                                delta: -1,
                              })
                            }
                            onNext={() =>
                              sendSetup(cycleAction, {
                                name: device.name,
                                delta: 1,
                              })
                            }
                            label={
                              device.device_type === "camera"
                                ? "profile"
                                : "mode"
                            }
                          />
                        ) : null}
                        <button
                          className="setup-button setup-button--compact"
                          type="button"
                          disabled={!selected}
                          onClick={() =>
                            sendSetup("setup_toggle_identify", {
                              name: device.name,
                            })
                          }
                        >
                          {identifying ? "Stop identify" : "Identify"}
                        </button>
                        <button
                          className="setup-button setup-button--compact"
                          type="button"
                          onClick={() =>
                            sendSetup("setup_open_subpanel", {
                              name: device.name,
                            })
                          }
                        >
                          Details
                        </button>
                      </div>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      )}
    </section>
  );
}

function CoraStep({
  setupState,
  selectedDeviceKeys,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  selectedDeviceKeys: Set<string>;
  sendSetup: SendSetup;
}) {
  // Devices the cora bridge relays. Sample sensors (imu/tactile/gripper),
  // episode-trigger buttons, and recording-metadata topics render one topic
  // row each. camera-cora is a relay device too, but its 4 image channels per
  // physical mount render as a grouped camera card instead of a topic row.
  const relayDevices = setupState.available_devices.filter(
    (device) =>
      isRelayCoraDevice(device.driver) && !isCameraCoraDevice(device.driver),
  );
  const cameraDevices = setupState.available_devices.filter((device) =>
    isCameraCoraDevice(device.driver),
  );
  // Group camera-cora rows (one AvailableDevice per channel) by physical mount.
  const cameraGroups = new Map<string, SetupAvailableDevice[]>();
  for (const device of cameraDevices) {
    const group = cameraGroups.get(device.id) ?? [];
    group.push(device);
    cameraGroups.set(device.id, group);
  }
  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Cora</h2>
          <p>
            Select cora bridge topics to record. Sample sensors stream into the
            episode; episode-trigger buttons drive recording start/stop;
            recording-metadata topics merge into one writer. Cora cameras record
            their H.264 stream by default; raw frames are opt-in.
          </p>
        </div>
      </header>

      {cameraGroups.size > 0 && (
        <div className="setup-cora-cameras">
          {[...cameraGroups.entries()].map(([mountId, channels]) => (
            <CoraCameraGroup
              key={mountId}
              channels={channels}
              selectedDeviceKeys={selectedDeviceKeys}
              sendSetup={sendSetup}
            />
          ))}
        </div>
      )}

      {relayDevices.length === 0 ? (
        <div className="setup-empty">
          No cora relay topics discovered. The bridge auto-starts during
          discovery; if this stays empty, no supported cora topic is publishing
          data.
        </div>
      ) : (
        <div className="setup-table-wrap">
          <table className="setup-table">
            <thead>
              <tr>
                <th>Use</th>
                <th>Topic</th>
                <th>Produces</th>
                <th>Driver</th>
                <th>Config name</th>
                <th>Actions</th>
              </tr>
            </thead>
            <tbody>
              {relayDevices.map((device) => {
                const selected = selectedDeviceKeys.has(
                  deviceIdentityKey(device.current),
                );
                const channel = primaryChannel(device.current);
                const topic = coraChannelTopic(channel) ?? device.id;
                return (
                  <tr
                    key={device.name}
                    className={
                      selected ? "setup-table__row--selected" : undefined
                    }
                  >
                    <td>
                      <input
                        aria-label={`Use ${topic}`}
                        type="checkbox"
                        checked={selected}
                        onChange={() =>
                          sendSetup("setup_toggle_device", {
                            name: device.name,
                          })
                        }
                      />
                    </td>
                    <td>
                      <span className="setup-device__name">{topic}</span>
                    </td>
                    <td>{coraChannelRoleLabel(channel)}</td>
                    <td>{device.driver}</td>
                    <td className="setup-table__input-cell">
                      <EditableTextField
                        ariaLabel={`Config name for ${topic}`}
                        value={deviceRowChannelName(device)}
                        disabled={!selected}
                        onCommit={(value) =>
                          sendSetup("setup_set_device_name", {
                            name: device.name,
                            value,
                          })
                        }
                      />
                    </td>
                    <td>
                      <div className="setup-row-actions">
                        <button
                          className="setup-button setup-button--compact"
                          type="button"
                          onClick={() =>
                            sendSetup("setup_open_subpanel", {
                              name: device.name,
                            })
                          }
                        >
                          Details
                        </button>
                      </div>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      )}
    </section>
  );
}

/// One physical cora camera mount: a card headed by the mount name with one row
/// per relayed channel (left/right × raw/h264). Each row exposes a single
/// channel-level `Enabled` toggle bound to `channel.enabled` via
/// `setup_subpanel_toggle_enabled` (targets a channel by name without an open
/// subpanel): when off the device process never subscribes the channel, so
/// nothing is relayed or forwarded — use this to silence idle raw streams.
/// Per-channel preview/record granularity lives in the subpanel, not here.
function CoraCameraGroup({
  channels,
  selectedDeviceKeys,
  sendSetup,
}: {
  channels: SetupAvailableDevice[];
  selectedDeviceKeys: Set<string>;
  sendSetup: SendSetup;
}) {
  const header = channels[0]?.current.name ?? channels[0]?.id ?? "Cora camera";
  return (
    <div className="setup-cora-camera-card">
      <header className="setup-cora-camera-card__header">
        <span className="setup-device__name">{header}</span>
        <span className="setup-cora-camera-card__sub">{channels[0]?.id}</span>
      </header>
      <table className="setup-table">
        <thead>
          <tr>
            <th>Enabled</th>
            <th>Channel</th>
            <th>Stream</th>
            <th>Topic</th>
            <th>Config name</th>
          </tr>
        </thead>
        <tbody>
          {channels.map((device) => {
            const channel = primaryChannel(device.current);
            const topic = coraChannelTopic(channel) ?? device.id;
            // The channel is always present for a discovered mount; the
            // operator decision the card surfaces is whether it is enabled at
            // all (relayed/forwarded). Default `enabled` to true (channels are
            // configured on by default); preview/record granularity lives in
            // the subpanel.
            const isEnabled = channel?.enabled ?? true;
            const present = selectedDeviceKeys.has(
              deviceIdentityKey(device.current),
            );
            const label =
              channel?.channel_label ?? channel?.channel_type ?? topic;
            return (
              <tr key={device.name}>
                <td>
                  <input
                    aria-label={`Enable ${label}`}
                    type="checkbox"
                    checked={isEnabled}
                    onChange={() =>
                      sendSetup("setup_subpanel_toggle_enabled", {
                        name: device.name,
                      })
                    }
                  />
                </td>
                <td>
                  <span className="setup-device__name">{label}</span>
                </td>
                <td>{cameraCoraChannelKindLabel(channel)}</td>
                <td>{topic}</td>
                <td className="setup-table__input-cell">
                  <EditableTextField
                    ariaLabel={`Config name for ${label}`}
                    value={deviceRowChannelName(device)}
                    disabled={!present}
                    onCommit={(value) =>
                      sendSetup("setup_set_device_name", {
                        name: device.name,
                        value,
                      })
                    }
                  />
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}

function StatesStep({
  setupState,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  sendSetup: SendSetup;
}) {
  const stateRows = buildStateRows(setupState);
  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>States</h2>
          <p>Choose which robot states are published and recorded.</p>
        </div>
      </header>
      {stateRows.length === 0 ? (
        <div className="setup-empty">
          No selected robot channels expose editable states.
        </div>
      ) : (
        <div className="setup-table-wrap">
          <table className="setup-table">
            <thead>
              <tr>
                <th>Channel</th>
                <th>State</th>
                <th>Publish</th>
                <th>Record</th>
              </tr>
            </thead>
            <tbody>
              {stateRows.map((row) => (
                <tr key={`${row.deviceName}:${row.stateKind}`}>
                  <td>{row.channelLabel}</td>
                  <td>{row.stateKind}</td>
                  <td>
                    <input
                      aria-label={`Publish ${row.stateKind} for ${row.channelLabel}`}
                      type="checkbox"
                      checked={row.isPublished}
                      onChange={() =>
                        sendSetup("setup_toggle_publish_state", {
                          name: row.deviceName,
                          value: row.stateKind,
                        })
                      }
                    />
                  </td>
                  <td>
                    <input
                      aria-label={`Record ${row.stateKind} for ${row.channelLabel}`}
                      type="checkbox"
                      checked={row.isRecorded}
                      onChange={() =>
                        sendSetup("setup_toggle_recorded_state", {
                          name: row.deviceName,
                          value: row.stateKind,
                        })
                      }
                    />
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
    </section>
  );
}

function PairingStep({
  setupState,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  sendSetup: SendSetup;
}) {
  const [newPair, setNewPair] = useState<{
    policy: PairPolicy;
    leader: string;
    follower: string;
    ratio: string;
    cartesianTransform: [string, string, string, string, string, string, string];
    cartesianScales: [string, string, string];
    ruckigSmoothingEnabled: boolean;
  }>({
    policy: "direct-joint",
    leader: "",
    follower: "",
    ratio: "1.0",
    cartesianTransform: ["0", "0", "0", "0", "0", "0", "1"],
    cartesianScales: ["1", "1", "1"],
    ruckigSmoothingEnabled: true,
  });
  const leaderOptions = eligibleLeaderOptions(setupState, newPair.policy);
  const selectedLeader =
    optionFromKey(leaderOptions, newPair.leader) ?? leaderOptions[0] ?? null;
  const selectedLeaderKey = selectedLeader ? optionKey(selectedLeader) : "";
  const followerOptions = eligibleFollowerOptions(
    setupState,
    newPair.policy,
    selectedLeader ?? undefined,
  );
  const selectedFollower =
    optionFromKey(followerOptions, newPair.follower) ??
    followerOptions[0] ??
    null;
  const selectedFollowerKey = selectedFollower
    ? optionKey(selectedFollower)
    : "";

  const createPairing = () => {
    if (!selectedLeader || !selectedFollower) {
      return;
    }
    const ratioPart =
      newPair.policy === "parallel" ? `;ratio=${newPair.ratio || "1.0"}` : "";
    const cartesianTransformPart =
      newPair.policy === "cartesian"
        ? `;cartesian_base_transform=${newPair.cartesianTransform.join(",")}`
        : "";
    const cartesianScalesPart =
      newPair.policy === "cartesian"
        ? `;cartesian_position_scales=${newPair.cartesianScales.join(",")}`
        : "";
    const ruckigPart = newPair.ruckigSmoothingEnabled
      ? ""
      : ";ruckig_smoothing_enabled=false";
    sendSetup("setup_create_pairing", {
      value: `${newPair.policy};${selectedLeader.deviceName}|${selectedLeader.channelType};${selectedFollower.deviceName}|${selectedFollower.channelType}${ratioPart}${cartesianTransformPart}${cartesianScalesPart}${ruckigPart}`,
    });
  };

  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Pairing</h2>
          <p>Configure leader to follower teleoperation mappings.</p>
        </div>
      </header>

      {setupState.config.pairings.length === 0 ? (
        <div className="setup-empty">No pairings configured yet.</div>
      ) : (
        <div className="setup-table-wrap">
          <table className="setup-table setup-table--pairing">
            <thead>
              <tr>
                <th>Policy</th>
                <th>Leader</th>
                <th>Follower</th>
                <th>Mapping tuning</th>
                <th>Ruckig smoothing</th>
                <th>Actions</th>
              </tr>
            </thead>
            <tbody>
              {setupState.config.pairings.map((pair, index) => (
                <PairingRow
                  key={`${pair.leader_device}:${pair.leader_channel_type}:${index}`}
                  pair={pair}
                  index={index}
                  setupState={setupState}
                  sendSetup={sendSetup}
                />
              ))}
            </tbody>
          </table>
        </div>
      )}

      <form
        className="setup-new-pair"
        onSubmit={(event) => {
          event.preventDefault();
          createPairing();
        }}
      >
        <div className="setup-new-pair__title">Create pairing</div>
        <label className="setup-select-field">
          <span>Policy</span>
          <select
            aria-label="New pairing policy"
            value={newPair.policy}
            onChange={(event) =>
              setNewPair((current) => ({
                ...current,
                policy: event.target.value as PairPolicy,
                leader: "",
                follower: "",
              }))
            }
          >
            {POLICY_OPTIONS.map((option) => (
              <option key={option.policy} value={option.policy}>
                {option.label}
              </option>
            ))}
          </select>
        </label>
        <label className="setup-select-field">
          <span>Leader</span>
          <select
            aria-label="New pairing leader"
            value={selectedLeaderKey}
            onChange={(event) =>
              setNewPair((current) => ({
                ...current,
                leader: event.target.value,
                follower: "",
              }))
            }
            disabled={leaderOptions.length === 0}
          >
            {leaderOptions.length === 0 ? (
              <option value="">No eligible leaders</option>
            ) : null}
            {leaderOptions.map((option) => (
              <option key={optionKey(option)} value={optionKey(option)}>
                {formatPairEndpointLabel(option)}
              </option>
            ))}
          </select>
        </label>
        <label className="setup-select-field">
          <span>Follower</span>
          <select
            aria-label="New pairing follower"
            value={selectedFollowerKey}
            onChange={(event) =>
              setNewPair((current) => ({
                ...current,
                follower: event.target.value,
              }))
            }
            disabled={followerOptions.length === 0}
          >
            {followerOptions.length === 0 ? (
              <option value="">No eligible followers</option>
            ) : null}
            {followerOptions.map((option) => (
              <option key={optionKey(option)} value={optionKey(option)}>
                {formatPairEndpointLabel(option)}
              </option>
            ))}
          </select>
        </label>
        {newPair.policy === "parallel" ? (
          <label className="setup-select-field">
            <span>Ratio</span>
            <input
              aria-label="New parallel pairing ratio"
              value={newPair.ratio}
              onChange={(event) =>
                setNewPair((current) => ({
                  ...current,
                  ratio: event.target.value,
                }))
              }
            />
          </label>
        ) : null}
        {newPair.policy === "cartesian"
          ? [
              <fieldset
                aria-label="New Cartesian base transform"
                className="setup-cartesian-transform"
                key="base-transform"
              >
                <legend>Base transform</legend>
                <div className="setup-cartesian-transform__group">
                  <span>Translation</span>
                  {(["X", "Y", "Z"] as const).map((axis, axisIndex) => (
                    <label key={axis}>
                      <span>{axis}</span>
                      <input
                        aria-label={`New Cartesian base translation ${axis}`}
                        value={newPair.cartesianTransform[axisIndex]}
                        onChange={(event) =>
                          setNewPair((current) => {
                            const cartesianTransform = [
                              ...current.cartesianTransform,
                            ] as typeof current.cartesianTransform;
                            cartesianTransform[axisIndex] = event.target.value;
                            return { ...current, cartesianTransform };
                          })
                        }
                      />
                    </label>
                  ))}
                </div>
                <div className="setup-cartesian-transform__group">
                  <span>Quaternion</span>
                  {(["X", "Y", "Z", "W"] as const).map((axis, axisIndex) => {
                    const transformIndex = axisIndex + 3;
                    return (
                      <label key={axis}>
                        <span>{axis}</span>
                        <input
                          aria-label={`New Cartesian base quaternion ${axis}`}
                          value={newPair.cartesianTransform[transformIndex]}
                          onChange={(event) =>
                            setNewPair((current) => {
                              const cartesianTransform = [
                                ...current.cartesianTransform,
                              ] as typeof current.cartesianTransform;
                              cartesianTransform[transformIndex] = event.target.value;
                              return { ...current, cartesianTransform };
                            })
                          }
                        />
                      </label>
                    );
                  })}
                </div>
              </fieldset>,
              ...(["X", "Y", "Z"] as const).map((axis, axisIndex) => (
                <label className="setup-select-field" key={`scale-${axis}`}>
                  <span>{axis} scale</span>
                  <input
                    aria-label={`New Cartesian ${axis} scale`}
                    value={newPair.cartesianScales[axisIndex]}
                    onChange={(event) =>
                      setNewPair((current) => {
                        const cartesianScales: [string, string, string] = [
                          ...current.cartesianScales,
                        ];
                        cartesianScales[axisIndex] = event.target.value;
                        return { ...current, cartesianScales };
                      })
                    }
                  />
                </label>
              )),
            ]
          : null}
        <label className="setup-select-field">
          <span>Ruckig smoothing</span>
          <input
            aria-label="New pairing Ruckig smoothing"
            checked={newPair.ruckigSmoothingEnabled}
            type="checkbox"
            onChange={(event) => {
              const checked = event.currentTarget.checked;
              setNewPair((current) => ({
                ...current,
                ruckigSmoothingEnabled: checked,
              }));
            }}
          />
        </label>
        <button
          className="setup-button setup-button--primary"
          type="submit"
          disabled={!selectedLeader || !selectedFollower}
        >
          Create
        </button>
      </form>
    </section>
  );
}

function PairingRow({
  pair,
  index,
  setupState,
  sendSetup,
}: {
  pair: SetupChannelPairing;
  index: number;
  setupState: SetupStateMessage;
  sendSetup: SendSetup;
}) {
  const policy = pair.mapping as PairPolicy;
  const currentLeader = pairEndpointOption(
    pair.leader_device,
    pair.leader_channel_type,
  );
  const currentFollower = pairEndpointOption(
    pair.follower_device,
    pair.follower_channel_type,
  );
  const leaderOptions = ensureOption(
    eligibleLeaderOptions(setupState, policy, index),
    currentLeader,
  );
  const selectedLeader =
    optionFromKey(leaderOptions, optionKey(currentLeader)) ?? currentLeader;
  const followerOptions = ensureOption(
    eligibleFollowerOptions(setupState, policy, selectedLeader, index),
    currentFollower,
  );

  return (
    <tr>
      <td>
        <div className="setup-row-actions">
          <span className="setup-pill">{policy}</span>
          <CycleButtons
            label="policy"
            onPrev={() =>
              sendSetup("setup_cycle_pair_mapping", { index, delta: -1 })
            }
            onNext={() =>
              sendSetup("setup_cycle_pair_mapping", { index, delta: 1 })
            }
          />
        </div>
      </td>
      <td>
        <select
          aria-label={`Leader for pairing ${index + 1}`}
          value={optionKey(currentLeader)}
          onChange={(event) =>
            sendSetup("setup_set_pairing_leader", {
              index,
              value: event.target.value,
            })
          }
        >
          {leaderOptions.map((option) => (
            <option key={optionKey(option)} value={optionKey(option)}>
              {formatPairEndpointLabel(option)}
            </option>
          ))}
        </select>
      </td>
      <td>
        <select
          aria-label={`Follower for pairing ${index + 1}`}
          value={optionKey(currentFollower)}
          onChange={(event) =>
            sendSetup("setup_set_pairing_follower", {
              index,
              value: event.target.value,
            })
          }
        >
          {followerOptions.map((option) => (
            <option key={optionKey(option)} value={optionKey(option)}>
              {formatPairEndpointLabel(option)}
            </option>
          ))}
        </select>
      </td>
      <td>
        {policy === "parallel" ? (
          <EditableTextField
            ariaLabel={`Parallel ratio for pairing ${index + 1}`}
            value={String(pair.joint_scales[0] ?? 1)}
            onCommit={(value) =>
              sendSetup("setup_set_pairing_ratio", { index, value })
            }
          />
        ) : policy === "cartesian" ? (
          <div className="setup-cartesian-tuning">
            <fieldset
              aria-label={`Cartesian base transform for pairing ${index + 1}`}
              className="setup-cartesian-transform setup-cartesian-transform--compact"
            >
              <legend>Base transform</legend>
              <div className="setup-cartesian-transform__group">
                <span>Translation</span>
                {(["X", "Y", "Z"] as const).map((axis, axisIndex) => {
                  const transform = pair.cartesian_base_transform ?? [0, 0, 0, 0, 0, 0, 1];
                  return (
                    <label key={axis}>
                      <span>{axis}</span>
                      <EditableTextField
                        ariaLabel={`Cartesian base translation ${axis} for pairing ${index + 1}`}
                        value={String(transform[axisIndex])}
                        onCommit={(value) => {
                          const updated = transform.map(String);
                          updated[axisIndex] = value;
                          sendSetup("setup_set_cartesian_base_transform", {
                            index,
                            value: updated.join(","),
                          });
                        }}
                      />
                    </label>
                  );
                })}
              </div>
              <div className="setup-cartesian-transform__group">
                <span>Quaternion</span>
                {(["X", "Y", "Z", "W"] as const).map((axis, axisIndex) => {
                  const transform = pair.cartesian_base_transform ?? [0, 0, 0, 0, 0, 0, 1];
                  const transformIndex = axisIndex + 3;
                  return (
                    <label key={axis}>
                      <span>{axis}</span>
                      <EditableTextField
                        ariaLabel={`Cartesian base quaternion ${axis} for pairing ${index + 1}`}
                        value={String(transform[transformIndex])}
                        onCommit={(value) => {
                          const updated = transform.map(String);
                          updated[transformIndex] = value;
                          sendSetup("setup_set_cartesian_base_transform", {
                            index,
                            value: updated.join(","),
                          });
                        }}
                      />
                    </label>
                  );
                })}
              </div>
            </fieldset>
            <div className="setup-cartesian-scales">
              {(["X", "Y", "Z"] as const).map((axis, axisIndex) => {
                const scales = pair.cartesian_position_scales ?? [1, 1, 1];
                return (
                  <label key={axis}>
                    <span>{axis}</span>
                    <EditableTextField
                      ariaLabel={`Cartesian ${axis} scale for pairing ${index + 1}`}
                      value={String(scales[axisIndex])}
                      onCommit={(value) => {
                        const updated = scales.map(String);
                        updated[axisIndex] = value;
                        sendSetup("setup_set_cartesian_position_scales", {
                          index,
                          value: updated.join(","),
                        });
                      }}
                    />
                  </label>
                );
              })}
            </div>
          </div>
        ) : (
          <span className="setup-muted">n/a</span>
        )}
      </td>
      <td>
        <input
          aria-label={`Ruckig smoothing for pairing ${index + 1}`}
          checked={pair.ruckig_smoothing_enabled ?? true}
          type="checkbox"
          onChange={(event) =>
            sendSetup("setup_set_pairing_ruckig_smoothing", {
              index,
              value: String(event.currentTarget.checked),
            })
          }
        />
      </td>
      <td>
        <button
          className="setup-button setup-button--danger setup-button--compact"
          type="button"
          onClick={() => sendSetup("setup_remove_pairing", { index })}
        >
          Remove
        </button>
      </td>
    </tr>
  );
}

function SettingsStep({
  setupState,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  sendSetup: SendSetup;
}) {
  const fields = buildSettingsFields(setupState);
  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Settings</h2>
          <p>Project metadata, storage, service ports, and runtime knobs.</p>
        </div>
      </header>
      <div className="setup-form-grid">
        {fields.map((field) => (
          <SetupFieldRow key={field.id} field={field} sendSetup={sendSetup} />
        ))}
      </div>
    </section>
  );
}

function OverviewStep({
  setupState,
  sendSetup,
}: {
  setupState: SetupStateMessage;
  sendSetup: SendSetup;
}) {
  const cfg = setupState.config;
  const enabledChannels = cfg.devices.flatMap((device) =>
    device.channels
      .filter((channel) => channel.enabled !== false)
      .map((channel) => ({ device, channel })),
  );

  return (
    <section className="setup-section">
      <header className="setup-section__header">
        <div>
          <h2>Overview</h2>
          <p>Review the session config before writing it to disk.</p>
        </div>
        <div className="setup-section__actions">
          <button
            className="setup-button"
            type="button"
            onClick={() => sendSetup("setup_jump_step", { value: "devices" })}
          >
            Edit devices
          </button>
          <button
            className="setup-button"
            type="button"
            onClick={() => sendSetup("setup_jump_step", { value: "storage" })}
          >
            Edit settings
          </button>
          <button
            className="setup-button setup-button--primary"
            type="button"
            onClick={() => sendSetup("setup_save")}
          >
            Save config
          </button>
        </div>
      </header>

      <div className="setup-summary-grid">
        <SummaryItem
          label="Project"
          value={`${cfg.project_name} | ${cfg.mode}`}
        />
        <SummaryItem
          label="Episode"
          value={`${cfg.episode.format} @ ${cfg.episode.fps}fps, chunk ${
            cfg.episode.chunk_size ?? 1000
          }`}
        />
        <SummaryItem
          label="Storage"
          value={`${cfg.storage.backend} -> ${storageSummary(setupState)}`}
        />
        <SummaryItem
          label="UI"
          value={`${cfg.ui?.http_host ?? "0.0.0.0"}:${
            cfg.ui?.http_port ?? 3000
          }`}
        />
      </div>

      <div className="setup-list-block">
        <h3>Enabled channels</h3>
        {enabledChannels.length === 0 ? (
          <div className="setup-empty">No channels selected.</div>
        ) : (
          <ul className="setup-plain-list">
            {enabledChannels.map(({ device, channel }) => (
              <li key={`${device.name}:${channel.channel_type}`}>
                <span>
                  {device.name}/{channel.channel_type}
                </span>
                <span className="setup-muted">
                  {device.driver} | {channel.kind} |{" "}
                  {channel.kind === "camera" && channel.profile
                    ? `${channel.profile.width}x${channel.profile.height}@${channel.profile.fps}`
                    : channel.kind === "robot"
                      ? `dof=${channel.dof ?? "?"} mode=${channel.mode ?? "?"}`
                      : channel.kind}
                </span>
              </li>
            ))}
          </ul>
        )}
      </div>

      <div className="setup-list-block">
        <h3>Pairings</h3>
        {cfg.pairings.length === 0 ? (
          <div className="setup-empty">No teleoperation pairings.</div>
        ) : (
          <ul className="setup-plain-list">
            {cfg.pairings.map((pair, index) => (
              <li
                key={`${pair.leader_device}:${pair.follower_device}:${index}`}
              >
                <span>
                  {pair.leader_device}/{pair.leader_channel_type} -&gt;{" "}
                  {pair.follower_device}/{pair.follower_channel_type}
                </span>
                <span className="setup-muted">{pair.mapping}</span>
              </li>
            ))}
          </ul>
        )}
      </div>
    </section>
  );
}

function SetupSidebar({
  setupState,
  previewActive,
  previewConnected,
  frames,
  robotChannels,
  sensorChannels,
  streamInfo,
  sendSetup,
}: {
  setupState: SetupStateMessage | null;
  previewActive: boolean;
  previewConnected: boolean;
  frames: Map<string, CameraFrame>;
  robotChannels: Map<string, AggregatedRobotChannel>;
  sensorChannels: Map<string, AggregatedSensorChannel>;
  streamInfo: StreamInfoMessage | null;
  sendSetup: SendSetup;
}) {
  const subpanelDevice =
    setupState && setupState.subpanel_target
      ? (setupState.available_devices.find(
          (device) => device.name === setupState.subpanel_target,
        ) ?? null)
      : null;
  const configuredCameraNames =
    streamInfo?.cameras.map((camera) => camera.name) ??
    (setupState ? enabledCameraNames(setupState.config.devices) : []);
  const cameraNames = resolveCameraNames(
    configuredCameraNames,
    Array.from(frames.keys()),
  );
  const lockedByName = new Map<string, boolean>();
  for (const camera of streamInfo?.cameras ?? []) {
    lockedByName.set(camera.name, camera.scaling_locked === true);
  }
  const robotEntries = Array.from(robotChannels.values()).sort((a, b) =>
    a.name.localeCompare(b.name),
  );
  const sensorEntries = Array.from(sensorChannels.values()).sort((a, b) =>
    a.name.localeCompare(b.name),
  );
  const tactileScaleMaxN = sharedTactileScaleMax(sensorEntries);

  return (
    <aside className="setup-sidebar">
      {subpanelDevice ? (
        <ChannelSubpanel device={subpanelDevice} sendSetup={sendSetup} />
      ) : null}

      {previewActive ? (
        <section className="setup-live">
          <header className="setup-live__header">
            <div>
              <h2>Live preview</h2>
              <p>
                {previewConnected ? "Preview connected" : "Starting preview"}
              </p>
            </div>
          </header>
          <CameraGrid
            cameras={cameraNames.map((name) => ({
              name,
              frame: frames.get(name),
              scalingLocked: lockedByName.get(name) ?? false,
            }))}
          />
          <InfoPanel
            frames={frames}
            robotChannels={robotChannels}
            streamInfo={streamInfo}
            connected={previewConnected}
            orientation="vertical"
          />
          {robotEntries.length > 0 ? (
            <div className="robot-panels">
              {robotEntries.map((channel) => (
                <RobotStatePanel key={channel.name} channel={channel} />
              ))}
            </div>
          ) : null}
          {sensorEntries.length > 0 ? (
            <div className="sensor-panels">
              {sensorEntries.map((sensor) =>
                sensor.kind === "imu" ? (
                  <SensorImuPanel
                    key={sensor.name}
                    channel={sensor}
                    sampleRateHz={
                      streamInfo?.sensors?.find(
                        (entry) => entry.name === sensor.name,
                      )?.sample_rate_hz
                    }
                  />
                ) : (
                  <TactileHeatmapPanel
                    key={sensor.name}
                    channel={sensor}
                    scaleMaxN={tactileScaleMaxN}
                  />
                ),
              )}
            </div>
          ) : null}
        </section>
      ) : (
        <section className="setup-side-note">
          <h2>Preview idle</h2>
          <p>
            Use Identify on a selected device, or move to Overview, to start the
            visualizer and live preview socket.
          </p>
        </section>
      )}
    </aside>
  );
}

function ChannelSubpanel({
  device,
  sendSetup,
}: {
  device: SetupAvailableDevice;
  sendSetup: SendSetup;
}) {
  const fields = buildSubpanelFields(device);
  const channel = primaryChannel(device.current);
  return (
    <section className="setup-drawer">
      <header className="setup-drawer__header">
        <div>
          <h2>{device.display_name}</h2>
          <p>
            {device.current.name}/{channel?.channel_type ?? "channel"}
          </p>
        </div>
        <button
          className="setup-button setup-button--compact"
          type="button"
          onClick={() => sendSetup("setup_close_subpanel")}
        >
          Close
        </button>
      </header>
      {fields.length === 0 ? (
        <div className="setup-empty">No editable fields for this channel.</div>
      ) : (
        <div className="setup-form-grid">
          {fields.map((field) => (
            <SetupFieldRow
              key={field.id}
              field={field}
              targetName={device.name}
              sendSetup={sendSetup}
            />
          ))}
        </div>
      )}
    </section>
  );
}

function SetupFieldRow({
  field,
  targetName,
  sendSetup,
}: {
  field: SetupField;
  targetName?: string;
  sendSetup: SendSetup;
}) {
  const commandFields = (extra: SetupFields = {}): SetupFields => ({
    ...(targetName ? { name: targetName } : {}),
    ...(field.fieldKey ? { field: field.fieldKey } : {}),
    ...extra,
  });

  return (
    <div className="setup-field-row">
      {field.groupSubtitle ? (
        <div className="setup-field-row__group">{field.groupSubtitle}</div>
      ) : null}
      <div className="setup-field-row__body">
        <div className="setup-field-row__label">
          <span>{field.label}</span>
          {field.help ? (
            <span className="setup-field-row__help">{field.help}</span>
          ) : null}
        </div>
        <div className="setup-field-row__control">
          {field.kind === "text" && field.action ? (
            <EditableTextField
              ariaLabel={field.label}
              value={field.value}
              type={field.secret ? "password" : "text"}
              onCommit={(value) =>
                field.action
                  ? sendSetup(field.action, commandFields({ value }))
                  : undefined
              }
            />
          ) : null}
          {field.kind === "cycle" && field.action ? (
            <div className="setup-cycle">
              <span className="setup-cycle__value">{field.value}</span>
              <CycleButtons
                label={field.label}
                onPrev={() =>
                  field.action
                    ? sendSetup(field.action, commandFields({ delta: -1 }))
                    : undefined
                }
                onNext={() =>
                  field.action
                    ? sendSetup(field.action, commandFields({ delta: 1 }))
                    : undefined
                }
              />
            </div>
          ) : null}
          {field.kind === "toggle" && field.action ? (
            <label className="setup-toggle">
              <input
                type="checkbox"
                aria-label={field.label}
                checked={field.checked === true}
                onChange={() =>
                  field.action
                    ? sendSetup(field.action, commandFields())
                    : undefined
                }
              />
              <span>{field.checked ? "On" : "Off"}</span>
            </label>
          ) : null}
          {field.kind === "readonly" ? (
            <span className="setup-field-row__readonly">{field.value}</span>
          ) : null}
        </div>
      </div>
    </div>
  );
}

function EditableTextField({
  ariaLabel,
  value,
  onCommit,
  disabled = false,
  type = "text",
}: {
  ariaLabel: string;
  value: string;
  onCommit: (value: string) => void;
  disabled?: boolean;
  type?: "text" | "password";
}) {
  const [editState, setEditState] = useState({
    draft: value,
    dirty: false,
  });
  const draft = editState.dirty ? editState.draft : value;
  const dirty = editState.dirty && draft !== value;

  const apply = () => {
    if (disabled || !dirty) return;
    onCommit(draft);
    setEditState({ draft, dirty: false });
  };
  const reset = () => {
    setEditState({ draft: value, dirty: false });
  };

  return (
    <div className="setup-editable">
      <input
        aria-label={ariaLabel}
        type={type}
        value={draft}
        disabled={disabled}
        onChange={(event) => {
          setEditState({ draft: event.target.value, dirty: true });
        }}
        onKeyDown={(event) => {
          if (event.key === "Enter") {
            event.preventDefault();
            apply();
          } else if (event.key === "Escape") {
            event.preventDefault();
            reset();
          }
        }}
      />
      <button
        className="setup-button setup-button--compact"
        type="button"
        disabled={disabled || !dirty}
        onClick={apply}
      >
        Apply
      </button>
      {dirty ? (
        <button
          className="setup-button setup-button--compact"
          type="button"
          disabled={disabled}
          onClick={reset}
        >
          Reset
        </button>
      ) : null}
    </div>
  );
}

function CycleButtons({
  label,
  onPrev,
  onNext,
  disabled = false,
}: {
  label: string;
  onPrev: () => void;
  onNext: () => void;
  disabled?: boolean;
}) {
  return (
    <span className="setup-cycle-buttons">
      <button
        className="setup-button setup-button--compact"
        type="button"
        disabled={disabled}
        aria-label={`Previous ${label}`}
        onClick={onPrev}
      >
        Prev
      </button>
      <button
        className="setup-button setup-button--compact"
        type="button"
        disabled={disabled}
        aria-label={`Next ${label}`}
        onClick={onNext}
      >
        Next
      </button>
    </span>
  );
}

function SummaryItem({ label, value }: { label: string; value: string }) {
  return (
    <div className="setup-summary-item">
      <span>{label}</span>
      <strong>{value}</strong>
    </div>
  );
}

function optionKey(option: PairChannelOption): string {
  return `${option.deviceName}|${option.channelType}`;
}

function optionFromKey(
  options: PairChannelOption[],
  key: string,
): PairChannelOption | null {
  return options.find((option) => optionKey(option) === key) ?? null;
}

function pairEndpointOption(
  deviceName: string,
  channelType: string,
): PairChannelOption {
  return {
    deviceName,
    channelType,
    displayName: `${deviceName}/${channelType}`,
    label: `${deviceName}/${channelType}`,
  };
}

function ensureOption(
  options: PairChannelOption[],
  current: PairChannelOption,
): PairChannelOption[] {
  if (options.some((option) => optionKey(option) === optionKey(current))) {
    return options;
  }
  return [current, ...options];
}
