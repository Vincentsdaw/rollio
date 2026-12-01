// Copyright (c) 2025 Contributors to the Eclipse Foundation
//
// See the NOTICE file(s) distributed with this work for additional
// information regarding copyright ownership.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

use core::fmt::Debug;

use alloc::collections::BTreeMap;
use alloc::collections::BTreeSet;
use alloc::format;
use alloc::string::String;
#[cfg(feature = "std")]
use alloc::vec::Vec;

use iceoryx2::identifiers::UniqueNodeId;
use iceoryx2::node::{Node, NodeBuilder};
#[cfg(feature = "std")]
use iceoryx2::prelude::{CallbackProgression, SynchronousMultiplexing};
use iceoryx2::service::Service;
use iceoryx2::service::service_hash::ServiceHash;
use iceoryx2::service::static_config::StaticConfig;
use iceoryx2::service::static_config::messaging_pattern::MessagingPattern;
#[cfg(feature = "std")]
use iceoryx2::waitset::{WaitSet, WaitSetAttachmentId, WaitSetGuard, WaitSetRunResult};
#[cfg(feature = "std")]
use iceoryx2_cal::event::Event as CalEvent;
use iceoryx2_log::{fail, info, trace, warn};
use iceoryx2_services_tunnel_backend::traits::{
    Backend, Discovery, EventRelay, PublishSubscribeRelay, RelayBuilder, RelayFactory,
};
use iceoryx2_services_tunnel_backend::types::publish_subscribe::LoanFn;

use crate::discovery;
use crate::ports::event::EventPorts;
use crate::ports::publish_subscribe::PublishSubscribePorts;

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
pub enum CreationError {
    Node,
    ServiceName,
    Backend,
    DiscoverySubscriber,
}

impl core::fmt::Display for CreationError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "CreationError::{self:?}")
    }
}

impl core::error::Error for CreationError {}

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
pub enum DiscoveryError {
    DiscoveryOverBackend,
    DiscoveryOverService,
    DiscoveryOverTracker,
    PublishSubscribePortCreation,
    PublishSubscribeRelayCreation,
    EventPortsCreation,
    EventRelayCreation,
    DiscoveryAnnouncement,
}

impl core::fmt::Display for DiscoveryError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "DiscoveryError::{self:?}")
    }
}

impl core::error::Error for DiscoveryError {}

#[derive(Debug, Eq, PartialEq, Clone, Copy)]
pub enum PropagateError {
    PayloadPropagation,
    PayloadIngestion,
    EventPropagation,
    EventIngestion,
}

impl core::fmt::Display for PropagateError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "PropagateError::{self:?}")
    }
}

impl core::error::Error for PropagateError {}

#[cfg(feature = "std")]
#[derive(Debug, Eq, PartialEq, Clone, Copy)]
pub enum ReactiveRunError {
    WaitSetAttachment,
    WaitSetRun,
    Discovery,
    Propagation,
}

#[cfg(feature = "std")]
impl core::fmt::Display for ReactiveRunError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ReactiveRunError::{self:?}")
    }
}

#[cfg(feature = "std")]
impl core::error::Error for ReactiveRunError {}

#[derive(Debug)]
pub(crate) struct Ports<S: Service> {
    pub(crate) publish_subscribe: BTreeMap<ServiceHash, PublishSubscribePorts<S>>,
    pub(crate) event: BTreeMap<ServiceHash, EventPorts<S>>,
}

impl<S: Service> Ports<S> {
    pub fn new() -> Self {
        Self {
            publish_subscribe: BTreeMap::new(),
            event: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Default)]
pub struct Relays<S: Service, B: Backend<S>> {
    publish_subscribe: BTreeMap<ServiceHash, B::PublishSubscribeRelay>,
    event: BTreeMap<ServiceHash, B::EventRelay>,
}

impl<S: Service, B: Backend<S>> Relays<S, B> {
    pub fn new() -> Self {
        Self {
            publish_subscribe: BTreeMap::new(),
            event: BTreeMap::new(),
        }
    }
}

#[cfg(feature = "std")]
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ReactiveAction {
    LocalDiscovery,
    BackendDiscovery,
    PublishSubscribeLocalToBackend(ServiceHash),
    PublishSubscribeBackendToLocal(ServiceHash),
    EventLocalToBackend(ServiceHash),
    EventBackendToLocal(ServiceHash),
}

#[derive(Debug, Default)]
pub struct Config {
    pub discovery_service: Option<String>,
}

#[derive(Debug)]
pub struct Tunnel<S: Service, B: for<'a> Backend<S> + Debug> {
    node: Node<S>,
    backend: B,
    ports: Ports<S>,
    relays: Relays<S, B>,
    subscriber: Option<discovery::subscriber::DiscoverySubscriber<S>>,
    tracker: Option<discovery::tracker::DiscoveryTracker<S>>,
}

impl<S: Service, B: for<'a> Backend<S> + Debug> Tunnel<S, B> {
    pub fn create(
        tunnel_config: &Config,
        iceoryx_config: &iceoryx2::config::Config,
        backend_config: &<B as Backend<S>>::Config,
    ) -> Result<Self, CreationError> {
        let origin = format!(
            "Tunnel<{}, {}>::create()",
            core::any::type_name::<S>(),
            core::any::type_name::<B>()
        );

        trace!(
            from origin,
            "Creating Tunnel:\n{:?}\n{:?}\n{:?}",
            &tunnel_config, &iceoryx_config, &backend_config);

        let node = fail!(
            from origin,
            when NodeBuilder::new().config(iceoryx_config).create::<S>(),
            with CreationError::Node,
            "Failed to create Node"
        );

        let backend = fail!(
            from origin,
            when Backend::create(backend_config),
            with CreationError::Backend,
            "Failed to create provided Backend"
        );

        let (subscriber, tracker) = match &tunnel_config.discovery_service {
            Some(service_name) => {
                info!(from origin, "Local Discovery via Subscriber");

                let service_name = fail!(
                    from origin,
                    when service_name.as_str().try_into(),
                    with CreationError::ServiceName,
                    "Failed to create service name {}", service_name
                );

                let subscriber = fail!(
                    from origin,
                    when discovery::subscriber::DiscoverySubscriber::create(&node, service_name),
                    with CreationError::DiscoverySubscriber,
                    "Failed to create discovery subscriber"
                );

                (Some(subscriber), None)
            }
            None => {
                info!(from origin,"Local Discovery via Tracker");
                let tracker = discovery::tracker::DiscoveryTracker::create(iceoryx_config);
                (None, Some(tracker))
            }
        };

        Ok(Self {
            node,
            backend,
            ports: Ports::new(),
            relays: Relays::new(),
            subscriber,
            tracker,
        })
    }

    pub fn discover(&mut self) -> Result<(), DiscoveryError> {
        self.discover_over_iceoryx()?;
        self.discover_over_backend()?;

        Ok(())
    }

    pub fn discover_over_iceoryx(&mut self) -> Result<(), DiscoveryError> {
        let tunneled_services = self.tunneled_services();
        if let Some(subscriber) = &mut self.subscriber {
            fail!(
                from self,
                when subscriber.discover(|static_config| {
                    on_discovery(static_config, &self.node, &self.backend, &tunneled_services, &mut self.ports, &mut self.relays)
                }),
                with DiscoveryError::DiscoveryOverService,
                "Failed to discover services via subscriber to discovery service"
            );
        }
        if let Some(tracker) = &mut self.tracker {
            fail!(
                from self,
                when tracker.discover(|static_config| {
                    on_discovery(static_config, &self.node, &self.backend, &tunneled_services, &mut self.ports, &mut self.relays)
                }),
                with DiscoveryError::DiscoveryOverTracker,
                "Failed to discover services via discovery tracker"
            );
        }

        Ok(())
    }

    pub fn discover_over_backend(&mut self) -> Result<(), DiscoveryError> {
        let tunneled_services = self.tunneled_services();
        fail!(
            from self,
            when self.backend.discovery().discover(|static_config| {
                on_discovery(static_config, &self.node, &self.backend, &tunneled_services, &mut self.ports, &mut self.relays)
            }),
            with DiscoveryError::DiscoveryOverBackend,
            "Failed to discover services via Backend"
        );
        Ok(())
    }

    pub fn propagate(&mut self) -> Result<(), PropagateError> {
        for (service_hash, port) in &self.ports.publish_subscribe {
            match self.relays.publish_subscribe.get(service_hash) {
                Some(relay) => {
                    propagate_publish_subscribe_payloads::<S, B>(self.node.id(), port, relay)?;
                }
                None => {
                    warn!(from "Tunnel::propagate", "No relay available for {:?}", service_hash);
                    return Ok(());
                }
            };
        }

        for (service_hash, port) in &self.ports.event {
            match self.relays.event.get(service_hash) {
                Some(relay) => {
                    propagate_events::<S, B>(port, relay)?;
                }
                None => {
                    warn!(from "Tunnel::propagate", "No relay available for {:?}", service_hash);
                    return Ok(());
                }
            };
        }

        Ok(())
    }

    #[cfg(feature = "std")]
    pub fn run_reactive(
        &mut self,
        waitset: &WaitSet<S>,
    ) -> Result<WaitSetRunResult, ReactiveRunError>
    where
        <S::Event as CalEvent>::Listener: SynchronousMultiplexing,
    {
        loop {
            match self.process_reactive_once(waitset)? {
                WaitSetRunResult::AllEventsHandled => (),
                result => return Ok(result),
            }
        }
    }

    #[cfg(feature = "std")]
    pub fn process_reactive_once(
        &mut self,
        waitset: &WaitSet<S>,
    ) -> Result<WaitSetRunResult, ReactiveRunError>
    where
        <S::Event as CalEvent>::Listener: SynchronousMultiplexing,
    {
        self.process_reactive_once_impl(waitset, None)
    }

    #[cfg(feature = "std")]
    pub fn process_reactive_once_with_timeout(
        &mut self,
        waitset: &WaitSet<S>,
        timeout: core::time::Duration,
    ) -> Result<WaitSetRunResult, ReactiveRunError>
    where
        <S::Event as CalEvent>::Listener: SynchronousMultiplexing,
    {
        self.process_reactive_once_impl(waitset, Some(timeout))
    }

    #[cfg(feature = "std")]
    fn process_reactive_once_impl(
        &mut self,
        waitset: &WaitSet<S>,
        timeout: Option<core::time::Duration>,
    ) -> Result<WaitSetRunResult, ReactiveRunError>
    where
        <S::Event as CalEvent>::Listener: SynchronousMultiplexing,
    {
        let mut ready_actions = Vec::new();
        let result = {
            let attachments = self.attach_reactive(waitset)?;
            let mut ready_ids = Vec::new();

            let on_event = |id: WaitSetAttachmentId<S>| {
                ready_ids.push(id);
                CallbackProgression::Continue
            };

            let result = match timeout {
                Some(timeout) => fail!(
                    from "Tunnel::process_reactive_once_impl()",
                    when waitset.wait_and_process_once_with_timeout(on_event, timeout),
                    with ReactiveRunError::WaitSetRun,
                    "Failed to wait for reactive tunnel events"
                ),
                None => fail!(
                    from "Tunnel::process_reactive_once_impl()",
                    when waitset.wait_and_process_once(on_event),
                    with ReactiveRunError::WaitSetRun,
                    "Failed to wait for reactive tunnel events"
                ),
            };

            for ready_id in ready_ids {
                for (guard, action) in &attachments {
                    if WaitSetAttachmentId::from_guard(guard) == ready_id {
                        ready_actions.push(*action);
                    }
                }
            }

            result
        };

        for action in ready_actions {
            self.process_reactive_action(action)?;
        }

        Ok(result)
    }

    #[cfg(feature = "std")]
    fn attach_reactive<'waitset, 'attachment>(
        &'attachment self,
        waitset: &'waitset WaitSet<S>,
    ) -> Result<Vec<(WaitSetGuard<'waitset, 'attachment, S>, ReactiveAction)>, ReactiveRunError>
    where
        <S::Event as CalEvent>::Listener: SynchronousMultiplexing,
    {
        let mut attachments = Vec::new();

        if let Some(subscriber) = &self.subscriber {
            let guard = fail!(
                from self,
                when waitset.attach_notification(&subscriber.0),
                with ReactiveRunError::WaitSetAttachment,
                "Failed to attach local discovery subscriber to waitset"
            );
            attachments.push((guard, ReactiveAction::LocalDiscovery));
        }

        if let Some(readiness) = self.backend.discovery().readiness() {
            let guard = fail!(
                from self,
                when waitset.attach_notification(readiness),
                with ReactiveRunError::WaitSetAttachment,
                "Failed to attach backend discovery readiness to waitset"
            );
            attachments.push((guard, ReactiveAction::BackendDiscovery));
        }

        for (service_hash, port) in &self.ports.publish_subscribe {
            let guard = fail!(
                from self,
                when waitset.attach_notification(&port.subscriber),
                with ReactiveRunError::WaitSetAttachment,
                "Failed to attach publish-subscribe local readiness to waitset"
            );
            attachments.push((
                guard,
                ReactiveAction::PublishSubscribeLocalToBackend(*service_hash),
            ));
        }

        for (service_hash, relay) in &self.relays.publish_subscribe {
            if let Some(readiness) = relay.readiness() {
                let guard = fail!(
                    from self,
                    when waitset.attach_notification(readiness),
                    with ReactiveRunError::WaitSetAttachment,
                    "Failed to attach publish-subscribe backend readiness to waitset"
                );
                attachments.push((
                    guard,
                    ReactiveAction::PublishSubscribeBackendToLocal(*service_hash),
                ));
            }
        }

        for (service_hash, port) in &self.ports.event {
            let guard = fail!(
                from self,
                when waitset.attach_notification(&port.listener),
                with ReactiveRunError::WaitSetAttachment,
                "Failed to attach event local readiness to waitset"
            );
            attachments.push((guard, ReactiveAction::EventLocalToBackend(*service_hash)));
        }

        for (service_hash, relay) in &self.relays.event {
            if let Some(readiness) = relay.readiness() {
                let guard = fail!(
                    from self,
                    when waitset.attach_notification(readiness),
                    with ReactiveRunError::WaitSetAttachment,
                    "Failed to attach event backend readiness to waitset"
                );
                attachments.push((guard, ReactiveAction::EventBackendToLocal(*service_hash)));
            }
        }

        Ok(attachments)
    }

    #[cfg(feature = "std")]
    fn process_reactive_action(&mut self, action: ReactiveAction) -> Result<(), ReactiveRunError> {
        match action {
            ReactiveAction::LocalDiscovery => fail!(
                from self,
                when self.discover_over_iceoryx(),
                with ReactiveRunError::Discovery,
                "Failed to process local discovery readiness"
            ),
            ReactiveAction::BackendDiscovery => fail!(
                from self,
                when self.discover_over_backend(),
                with ReactiveRunError::Discovery,
                "Failed to process backend discovery readiness"
            ),
            ReactiveAction::PublishSubscribeLocalToBackend(service_hash) => fail!(
                from self,
                when self.propagate_publish_subscribe_local_to_backend(&service_hash),
                with ReactiveRunError::Propagation,
                "Failed to propagate local publish-subscribe data to backend"
            ),
            ReactiveAction::PublishSubscribeBackendToLocal(service_hash) => fail!(
                from self,
                when self.propagate_publish_subscribe_backend_to_local(&service_hash),
                with ReactiveRunError::Propagation,
                "Failed to ingest backend publish-subscribe data"
            ),
            ReactiveAction::EventLocalToBackend(service_hash) => fail!(
                from self,
                when self.propagate_event_local_to_backend(&service_hash),
                with ReactiveRunError::Propagation,
                "Failed to propagate local event to backend"
            ),
            ReactiveAction::EventBackendToLocal(service_hash) => fail!(
                from self,
                when self.propagate_event_backend_to_local(&service_hash),
                with ReactiveRunError::Propagation,
                "Failed to ingest backend event"
            ),
        }

        Ok(())
    }

    fn propagate_publish_subscribe_local_to_backend(
        &mut self,
        service_hash: &ServiceHash,
    ) -> Result<(), PropagateError> {
        let Some(port) = self.ports.publish_subscribe.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_publish_subscribe_local_to_backend",
                "No publish-subscribe port available for {:?}",
                service_hash
            );
            return Ok(());
        };

        let Some(relay) = self.relays.publish_subscribe.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_publish_subscribe_local_to_backend",
                "No publish-subscribe relay available for {:?}",
                service_hash
            );
            return Ok(());
        };

        propagate_publish_subscribe_payloads_to_backend::<S, B>(self.node.id(), port, relay)
    }

    fn propagate_publish_subscribe_backend_to_local(
        &mut self,
        service_hash: &ServiceHash,
    ) -> Result<(), PropagateError> {
        let Some(port) = self.ports.publish_subscribe.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_publish_subscribe_backend_to_local",
                "No publish-subscribe port available for {:?}",
                service_hash
            );
            return Ok(());
        };

        let Some(relay) = self.relays.publish_subscribe.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_publish_subscribe_backend_to_local",
                "No publish-subscribe relay available for {:?}",
                service_hash
            );
            return Ok(());
        };

        ingest_publish_subscribe_payloads_from_backend::<S, B>(port, relay)
    }

    fn propagate_event_local_to_backend(
        &mut self,
        service_hash: &ServiceHash,
    ) -> Result<(), PropagateError> {
        let Some(port) = self.ports.event.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_event_local_to_backend",
                "No event port available for {:?}",
                service_hash
            );
            return Ok(());
        };

        let Some(relay) = self.relays.event.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_event_local_to_backend",
                "No event relay available for {:?}",
                service_hash
            );
            return Ok(());
        };

        propagate_events_to_backend::<S, B>(port, relay)
    }

    fn propagate_event_backend_to_local(
        &mut self,
        service_hash: &ServiceHash,
    ) -> Result<(), PropagateError> {
        let Some(port) = self.ports.event.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_event_backend_to_local",
                "No event port available for {:?}",
                service_hash
            );
            return Ok(());
        };

        let Some(relay) = self.relays.event.get(service_hash) else {
            warn!(
                from "Tunnel::propagate_event_backend_to_local",
                "No event relay available for {:?}",
                service_hash
            );
            return Ok(());
        };

        ingest_events_from_backend::<S, B>(port, relay)
    }

    pub fn tunneled_services(&self) -> BTreeSet<ServiceHash> {
        self.ports
            .publish_subscribe
            .keys()
            .chain(self.ports.event.keys())
            .cloned()
            .collect()
    }
}

fn on_discovery<S: Service, B: Backend<S> + Debug>(
    static_config: &StaticConfig,
    node: &Node<S>,
    backend: &B,
    services: &BTreeSet<ServiceHash>,
    ports: &mut Ports<S>,
    relays: &mut Relays<S, B>,
) -> Result<(), DiscoveryError> {
    let origin = format!(
        "Tunnel<{}, {}>::on_discovery()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    if services.contains(static_config.service_hash()) {
        // Nothing to do.
        return Ok(());
    }

    info!(
        from origin,
        "Discovered {}({})",
        static_config.messaging_pattern(),
        static_config.name()
    );

    match static_config.messaging_pattern() {
        MessagingPattern::PublishSubscribe(_) => {
            setup_publish_subscribe(static_config, node, backend, ports, relays)
        }
        MessagingPattern::Event(_) => setup_event(static_config, node, backend, ports, relays),
        _ => {
            // Not supported. Nothing to do.
            info!(
                from origin,
                "Unsupported discovery {}({})",
                static_config.messaging_pattern(),
                static_config.name()
            );
            Ok(())
        }
    }
}

fn setup_publish_subscribe<S: Service, B: Backend<S> + Debug>(
    static_config: &StaticConfig,
    node: &Node<S>,
    backend: &B,
    ports: &mut Ports<S>,
    relays: &mut Relays<S, B>,
) -> Result<(), DiscoveryError> {
    let origin = format!(
        "Tunnel<{}, {}>::setup_publish_subscribe()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let service_hash = static_config.service_hash();

    let port = fail!(
        from origin,
        when PublishSubscribePorts::new(static_config, node),
        with DiscoveryError::PublishSubscribePortCreation,
        "Failed to create publish-subscribe ports"
    );
    ports.publish_subscribe.insert(*service_hash, port);

    let relay = fail!(
        from origin,
        when backend
            .relay_builder()
            .publish_subscribe(static_config)
            .create(),
        with DiscoveryError::PublishSubscribeRelayCreation,
        "Failed to create publish-subscribe relay"
    );
    relays.publish_subscribe.insert(*service_hash, relay);

    fail!(
        from origin,
        when backend.discovery().announce(static_config),
        with DiscoveryError::DiscoveryAnnouncement,
        "Failed to announce service over backend"
    );

    Ok(())
}

fn setup_event<S: Service, B: Backend<S> + Debug>(
    static_config: &StaticConfig,
    node: &Node<S>,
    backend: &B,
    ports: &mut Ports<S>,
    relays: &mut Relays<S, B>,
) -> Result<(), DiscoveryError> {
    let origin = format!(
        "Tunnel<{}, {}>::setup_event()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let service_hash = static_config.service_hash();

    let port = fail!(
        from origin,
        when EventPorts::new(static_config, node),
        with DiscoveryError::EventPortsCreation,
        "Failed to create event ports"
    );
    ports.event.insert(*service_hash, port);

    let relay = fail!(
        from origin,
        when backend
            .relay_builder()
            .event(static_config)
            .create(),
        with DiscoveryError::EventRelayCreation,
        "Failed to create event relay"
    );
    relays.event.insert(*service_hash, relay);

    fail!(
        from origin,
        when backend.discovery().announce(static_config),
        with DiscoveryError::DiscoveryAnnouncement,
        "Failed to announce service over backend"
    );

    Ok(())
}

fn propagate_publish_subscribe_payloads<S: Service, B: Backend<S> + Debug>(
    node_id: &UniqueNodeId,
    port: &PublishSubscribePorts<S>,
    relay: &B::PublishSubscribeRelay,
) -> Result<(), PropagateError> {
    propagate_publish_subscribe_payloads_to_backend::<S, B>(node_id, port, relay)?;
    ingest_publish_subscribe_payloads_from_backend::<S, B>(port, relay)?;

    Ok(())
}

fn propagate_publish_subscribe_payloads_to_backend<S: Service, B: Backend<S> + Debug>(
    node_id: &UniqueNodeId,
    port: &PublishSubscribePorts<S>,
    relay: &B::PublishSubscribeRelay,
) -> Result<(), PropagateError> {
    let origin = format!(
        "Tunnel<{}, {}>::propagate_publish_subscribe_payloads_to_backend()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let propagated = fail!(
        from origin,
        when port.receive(node_id, |sample| {
            relay.send(sample)
        }),
        with PropagateError::PayloadPropagation,
        "Failed to receive publish-subscribe payload for propagation"
    );
    if propagated {
        info!(
            from origin,
            "Propagated {}({})",
            port.static_config.messaging_pattern(),
            port.static_config.name()
        );
    }

    Ok(())
}

fn ingest_publish_subscribe_payloads_from_backend<S: Service, B: Backend<S> + Debug>(
    port: &PublishSubscribePorts<S>,
    relay: &B::PublishSubscribeRelay,
) -> Result<(), PropagateError> {
    let origin = format!(
        "Tunnel<{}, {}>::ingest_publish_subscribe_payloads_from_backend()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let ingested = fail!(
        from origin,
        when port.send(|loan: &mut LoanFn<_, _>| {
            relay.receive::<_>(&mut |size| {
            loan(size)})
        }),
        with PropagateError::PayloadIngestion,
        "Failed to ingest publish-subscribe payload received from backend"
    );
    if ingested {
        info!(
            from origin,
            "Ingested {}({})",
            port.static_config.messaging_pattern(),
            port.static_config.name()
        );
    }

    Ok(())
}

fn propagate_events<S: Service, B: Backend<S> + Debug>(
    port: &EventPorts<S>,
    relay: &B::EventRelay,
) -> Result<(), PropagateError> {
    propagate_events_to_backend::<S, B>(port, relay)?;
    ingest_events_from_backend::<S, B>(port, relay)?;

    Ok(())
}

fn propagate_events_to_backend<S: Service, B: Backend<S> + Debug>(
    port: &EventPorts<S>,
    relay: &B::EventRelay,
) -> Result<(), PropagateError> {
    let origin = format!(
        "Tunnel<{}, {}>::propagate_events_to_backend()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let propagated = fail!(
        from origin,
        when port.receive(|id| {
            relay.send(id)
        }),
        with PropagateError::EventPropagation,
        "Failed to receive events for propagation"
    );
    if propagated {
        info!(
            from origin,
            "Propagated {}({})",
            port.static_config.messaging_pattern(),
            port.static_config.name()
        );
    }

    Ok(())
}

fn ingest_events_from_backend<S: Service, B: Backend<S> + Debug>(
    port: &EventPorts<S>,
    relay: &B::EventRelay,
) -> Result<(), PropagateError> {
    let origin = format!(
        "Tunnel<{}, {}>::ingest_events_from_backend()",
        core::any::type_name::<S>(),
        core::any::type_name::<B>()
    );

    let ingested = fail!(
        from origin,
        when port.send(|| {
            relay.receive()
        }),
        with PropagateError::EventIngestion,
        "Failed to ingest event received from backend"
    );
    if ingested {
        info!(
            from origin,
            "Ingested {}({})",
            port.static_config.messaging_pattern(),
            port.static_config.name()
        );
    }

    Ok(())
}
