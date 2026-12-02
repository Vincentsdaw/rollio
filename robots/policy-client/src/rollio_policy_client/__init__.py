"""Algorithm-side client for ``rollio-device-cmd`` and ``rollio-device-cmd-native``.

Picks a transport (``websocket`` or ``iceoryx2``) at connect time. The
manifest schema and observation/action semantics are identical across
transports — application code is transport-agnostic.

Example::

    from rollio_policy_client import Client

    async def main():
        client = await Client.connect(
            transport="iceoryx2",
            bus_root="policy",
        )
        print(client.manifest.channels)
        async for obs in client.obs():
            ...
            for target in client.action_targets:
                await client.publish_action(
                    target,
                    values=[0.0] * target.value_len,
                    source=obs,
                    observation_recv_ts_us=obs.recv_ts_us,
                )
"""

from .client import Client, SyncClient
from .manifest import (
    Manifest,
    ManifestActionTarget,
    ManifestChannel,
    ManifestObservation,
    ManifestPublishState,
)
from .observation import (
    CameraObservation,
    ImageInput,
    Observation,
    ObservationInput,
    ObservationSnapshot,
    RobotInput,
    RobotStateObservation,
    SensorInput,
    SensorObservation,
    TypedStateInput,
    TypedStateObservation,
)

__all__ = [
    "CameraObservation",
    "Client",
    "ImageInput",
    "Manifest",
    "ManifestActionTarget",
    "ManifestChannel",
    "ManifestObservation",
    "ManifestPublishState",
    "Observation",
    "ObservationInput",
    "ObservationSnapshot",
    "RobotInput",
    "RobotStateObservation",
    "SensorInput",
    "SensorObservation",
    "SyncClient",
    "TypedStateInput",
    "TypedStateObservation",
]
