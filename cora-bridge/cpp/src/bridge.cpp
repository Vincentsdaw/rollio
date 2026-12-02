#include <cora/dds/dds_participant.h>
#include <cora/dds/dds_qos.h>
#include <fastdds/rtps/common/SerializedPayload.h>
#include <fastdds/rtps/resources/ResourceManagement.h>
#include <fastdds/rtps/writer/WriterDiscoveryInfo.h>

#include <chrono>
#include <cstring>
#include <fastdds/dds/core/status/StatusMask.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/DomainParticipantListener.hpp>
#include <fastdds/dds/domain/qos/DomainParticipantFactoryQos.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/DataReaderListener.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/qos/DataReaderQos.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TopicDataType.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "cora_bridge.h"
#include "std_msgs/msg/String.h"
#include "std_msgs/msg/StringPubSubTypes.h"

using namespace eprosima::fastdds::dds;
using eprosima::fastrtps::rtps::SerializedPayload_t;

namespace {

struct RawSample {
    std::vector<uint8_t> bytes;
};

// Type-erased: deserialize copies the CDR payload verbatim.
class RawCdrType : public TopicDataType {
public:
    explicit RawCdrType(const std::string& type_name) {
        setName(type_name.c_str());
        m_typeSize = 4u;  // small hint; PREALLOCATED_WITH_REALLOC grows per-sample
        m_isGetKeyDefined = false;
    }
    bool serialize(void*, SerializedPayload_t*) override {
        return false;
    }
    bool deserialize(SerializedPayload_t* payload, void* data) override {
        static_cast<RawSample*>(data)->bytes.assign(payload->data, payload->data + payload->length);
        return true;
    }
    std::function<uint32_t()> getSerializedSizeProvider(void* data) override {
        auto* s = static_cast<RawSample*>(data);
        return [s]() -> uint32_t { return static_cast<uint32_t>(s->bytes.size()); };
    }
    void* createData() override {
        return new RawSample();
    }
    void deleteData(void* data) override {
        delete static_cast<RawSample*>(data);
    }
    bool getKey(void*, eprosima::fastrtps::rtps::InstanceHandle_t*, bool) override {
        return false;
    }
};

// Persistent participant discovery: keeps (dds_topic -> {type, reliable}).
// note: accumulates discovered writers and does NOT remove on REMOVED_WRITER,
// so snapshot() may include stale topics whose writers have since gone away.
// This is intentional for the single-controller bridge; behavior left as-is.
class DiscoveryListener : public DomainParticipantListener {
public:
    struct Info {
        std::string type;
        uint8_t reliable;
    };
    void on_publisher_discovery(DomainParticipant*,
                                eprosima::fastrtps::rtps::WriterDiscoveryInfo&& info) override {
        // Runs on a Fast-DDS thread: an escaping exception is UB/terminate. Swallow all.
        try {
            if (info.status != eprosima::fastrtps::rtps::WriterDiscoveryInfo::DISCOVERED_WRITER)
                return;
            uint8_t reliable =
                info.info.m_qos.m_reliability.kind == RELIABLE_RELIABILITY_QOS ? 1 : 0;
            std::lock_guard<std::mutex> g(mu_);
            seen_[std::string(info.info.topicName().c_str())] =
                Info{std::string(info.info.typeName().c_str()), reliable};
        } catch (...) {
            // best-effort: drop this discovery event, keep the DDS thread alive
        }
    }
    std::map<std::string, Info> snapshot() {
        std::lock_guard<std::mutex> g(mu_);
        return seen_;
    }
    std::string type_for(const std::string& dds_topic) {
        std::lock_guard<std::mutex> g(mu_);
        auto it = seen_.find(dds_topic);
        return it == seen_.end() ? std::string() : it->second.type;
    }
    // 1 = writer offered RELIABLE, 0 = BEST_EFFORT, -1 = topic not discovered.
    int reliable_for(const std::string& dds_topic) {
        std::lock_guard<std::mutex> g(mu_);
        auto it = seen_.find(dds_topic);
        return it == seen_.end() ? -1 : static_cast<int>(it->second.reliable);
    }

private:
    std::mutex mu_;
    std::map<std::string, Info> seen_;
};

// Delivers each received RawSample to a C callback.
class RawReaderListener : public DataReaderListener {
public:
    RawReaderListener(std::string ros_topic, cora_raw_sample_cb_t cb, void* user)
        : ros_topic_(std::move(ros_topic)), cb_(cb), user_(user) {}
    void on_data_available(DataReader* reader) override {
        // Runs on a Fast-DDS reader thread: an escaping exception is UB/terminate.
        // Swallow everything so a single bad sample can never kill the DDS thread.
        try {
            RawSample sample;
            SampleInfo info;
            while (reader->take_next_sample(&sample, &info) ==
                   eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK) {
                if (!info.valid_data)
                    continue;
                uint64_t ts_us =
                    static_cast<uint64_t>(info.source_timestamp.seconds()) * 1'000'000ULL +
                    static_cast<uint64_t>(info.source_timestamp.nanosec()) / 1'000ULL;
                cb_(ros_topic_.c_str(), ts_us, sample.bytes.data(), sample.bytes.size(), user_);
                sample.bytes.clear();
            }
        } catch (...) {
            // best-effort: drop and keep the reader thread alive
        }
    }

private:
    std::string ros_topic_;
    cora_raw_sample_cb_t cb_;
    void* user_;
};

std::string ros_to_dds(const std::string& ros_topic) {
    std::string body = ros_topic;
    while (!body.empty() && body.front() == '/')
        body.erase(body.begin());
    return "rt/" + body;
}

struct RelayEntry {
    TypeSupport ts{nullptr};
    Topic* topic = nullptr;
    DataReader* reader = nullptr;
    std::unique_ptr<RawReaderListener> listener;
    int count = 0;
};

}  // namespace

// IDR RPC client handle. The cora RPCClient + control_msgs headers conflict
// with this TU's Fast-DDS includes, so the actual RPCClient lives in a separate
// translation unit (idr_rpc.cpp) behind an opaque pointer. `cora_idr_*` are its
// extern "C" entry points.
extern "C" void* cora_idr_client_create();
extern "C" int32_t cora_idr_client_call(void* client, const char* target, uint32_t timeout_ms);

struct cora_bridge_ctx {
    DiscoveryListener disco;
    std::mutex mu;
    std::map<std::string, RelayEntry> relays;  // keyed by dds_topic
    std::mutex idr_mu;
    void* idr_client = nullptr;  // owned by idr_rpc.cpp; leaked at shutdown
    // Reverse direction: iceoryx2 episode-status -> Cora DDS rt/web_recorder/states.
    // Lazily created on the first cora_bridge_publish_recorder_state call; the
    // topic/registered type are SDK-owned/cached, the writer is deleted in
    // cora_bridge_destroy.
    std::mutex recorder_mu;
    TypeSupport recorder_ts{nullptr};
    Topic* recorder_topic = nullptr;
    DataWriter* recorder_writer = nullptr;
};

cora_bridge_ctx_t* cora_bridge_create(int32_t domain_id, const char* participant_name) {
    // extern "C": an exception crossing into Rust is UB. Contain everything.
    try {
        if (!participant_name)
            return nullptr;
        framework::dds::DDSConfig cfg;
        cfg.domain_id = domain_id;
        cfg.participant_name = participant_name;
        cfg.use_shared_memory = true;
        cfg.use_udp = true;
        auto& sdk = framework::dds::DDSParticipant::instance();

        // Create the participant DISABLED so the discovery listener is attached
        // *before* discovery starts. Otherwise `initialize()` creates an already
        // enabled participant: Fast-DDS immediately exchanges EDP with endpoints
        // that already exist (robot_app runs before the bridge), and those
        // `on_publisher_discovery` callbacks fire in the gap before our
        // `set_listener()` and are lost forever — static writers never re-announce.
        // The result is an empty `cora/bridge/list` and "setup discovered no
        // devices". Toggling the factory's auto-enable off makes the SDK build the
        // participant (and its publisher/subscriber) disabled; we attach the
        // listener and only then `enable()`, so no discovery event is missed.
        const bool needs_init = !sdk.isInitialized();
        auto* factory = DomainParticipantFactory::get_instance();
        DomainParticipantFactoryQos fqos;
        bool prev_autoenable = true;
        if (needs_init && factory) {
            factory->get_qos(fqos);
            prev_autoenable = fqos.entity_factory().autoenable_created_entities;
            fqos.entity_factory().autoenable_created_entities = false;
            factory->set_qos(fqos);
        }

        const bool ok = !needs_init || sdk.initialize(cfg);

        // Restore the factory default so later entities (the IDR RPC reader/writer
        // and the per-topic relay readers) auto-enable as usual.
        if (needs_init && factory) {
            fqos.entity_factory().autoenable_created_entities = prev_autoenable;
            factory->set_qos(fqos);
        }
        if (!ok)
            return nullptr;
        auto* dp = sdk.participant();
        if (!dp)
            return nullptr;
        auto* ctx = new cora_bridge_ctx();
        // Listener first, then enable — so pre-existing writers are not missed.
        dp->set_listener(&ctx->disco, StatusMask::none());  // persistent discovery
        if (needs_init) {
            dp->enable();
            // The publisher/subscriber were created disabled alongside the
            // participant; enable them so relay readers and RPC entities work.
            if (auto* pub = sdk.publisher())
                pub->enable();
            if (auto* sub = sdk.subscriber())
                sub->enable();
        }
        // Warm the IDR RPC client at startup so its DDS discovery of the
        // `camera/idr/request` server overlaps bridge init. Otherwise the first
        // (latency-critical) episode IDR pays the full match latency *on the
        // bridge main loop* — cora_idr_client_call blocks until the server
        // matches, which both delays the keyframe by ~1s and starves relay
        // draining during that window. Best-effort: a null client here simply
        // falls back to lazy creation in cora_bridge_request_idr.
        ctx->idr_client = cora_idr_client_create();
        return ctx;
    } catch (...) {
        return nullptr;
    }
}

void cora_bridge_destroy(cora_bridge_ctx_t* ctx) {
    if (!ctx)
        return;
    // extern "C" + void: best-effort teardown, never let an exception escape into Rust.
    try {
        auto& sdk = framework::dds::DDSParticipant::instance();
        auto* sub = sdk.subscriber();
        {
            std::lock_guard<std::mutex> g(ctx->mu);
            // note: only the readers are torn down here. The topics/registered types are
            // SDK-owned/cached (DDSParticipant::topics_, freed by sdk.shutdown()), so they
            // are intentionally not deleted per-entry.
            for (auto& [topic, e] : ctx->relays) {
                if (e.reader) {
                    e.reader->set_listener(nullptr);
                    if (sub)
                        sub->delete_datareader(e.reader);
                }
            }
            ctx->relays.clear();
        }
        {
            // Tear down the reverse-direction recorder-state writer. Topic +
            // registered type are SDK-cached (freed by sdk.shutdown()).
            std::lock_guard<std::mutex> g(ctx->recorder_mu);
            if (ctx->recorder_writer) {
                if (auto* pub = sdk.publisher())
                    pub->delete_datawriter(ctx->recorder_writer);
                ctx->recorder_writer = nullptr;
            }
        }
        if (auto* dp = sdk.participant())
            dp->set_listener(nullptr, StatusMask::none());
        sdk.shutdown();
    } catch (...) {
        // swallow: teardown is best-effort
    }
    delete ctx;
}

int32_t cora_bridge_list_topics(cora_bridge_ctx_t* ctx, cora_topic_cb_t cb, void* user) {
    // extern "C": contain exceptions (snapshot() copies a std::map). On failure report ERR_NULL.
    try {
        if (!ctx || !cb)
            return CORA_BRIDGE_ERR_NULL;
        auto snap = ctx->disco.snapshot();
        int32_t n = 0;
        for (const auto& [dds_topic, info] : snap) {
            cb(dds_topic.c_str(), info.type.c_str(), info.reliable, user);
            ++n;
        }
        return n;
    } catch (...) {
        return CORA_BRIDGE_ERR_NULL;
    }
}

int32_t cora_bridge_relay_subscribe(cora_bridge_ctx_t* ctx, const char* ros_topic,
                                    uint32_t discover_ms, cora_raw_sample_cb_t sample_cb,
                                    void* user) {
    // extern "C": std::string / new RawCdrType / map insert can throw; contain it all.
    try {
        if (!ctx || !ros_topic || !sample_cb)
            return CORA_BRIDGE_ERR_NULL;
        const std::string dds_topic = ros_to_dds(ros_topic);

        std::lock_guard<std::mutex> g(ctx->mu);
        auto it = ctx->relays.find(dds_topic);
        if (it != ctx->relays.end()) {
            it->second.count += 1;
            return CORA_BRIDGE_OK;
        }

        std::string type_name;
        // note: holds ctx->mu during discovery wait; acceptable for single-controller bridge
        // (only blocks other relay ops; list_topics uses a separate lock).
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(discover_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            type_name = ctx->disco.type_for(dds_topic);
            if (!type_name.empty())
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (type_name.empty())
            return CORA_BRIDGE_ERR_TYPE_NOT_FOUND;

        auto& sdk = framework::dds::DDSParticipant::instance();
        auto* dp = sdk.participant();
        auto* sub = sdk.subscriber();
        if (!dp || !sub)
            return CORA_BRIDGE_ERR_DDS_INIT;

        RelayEntry e;
        e.ts = TypeSupport(new RawCdrType(type_name));
        auto reg = e.ts.register_type(dp);
        if (reg != eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK)
            return CORA_BRIDGE_ERR_READER;
        // note: type registration is intentionally left registered on the error paths below
        // (register_type is idempotent for the same name+type, so it is safely reused on retry).
        e.topic = sdk.getOrCreateTopic(dds_topic, type_name);
        if (!e.topic)
            return CORA_BRIDGE_ERR_READER;
        DataReaderQos rqos = sub->get_default_datareader_qos();
        // Match the discovered writer's reliability. DDS RxO: a RELIABLE reader
        // only matches a RELIABLE writer, so a reliable reader receives NOTHING
        // from a best_effort writer (e.g. tactile / gripper). A best_effort
        // reader matches both. We mirror the writer: reliable→reliable (keeps
        // the guarantee for e.g. button), best_effort/unknown→best_effort.
        rqos.reliability().kind = (ctx->disco.reliable_for(dds_topic) == 1)
                                      ? RELIABLE_RELIABILITY_QOS
                                      : BEST_EFFORT_RELIABILITY_QOS;
        // The default reader history is KEEP_LAST(1): under full-collect CPU
        // load the listener callback can lag a few sample intervals, and a
        // depth-1 history then overwrites/rejects samples — measured as ~70%
        // burst loss on the 90 Hz reliable IMU topics while idle selftests
        // stay clean. 64 deep (~0.7 s at 100 Hz) rides out scheduler stalls;
        // payloads are small (<=1.2 KiB) so the preallocated cost is trivial.
        rqos.history().kind = eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
        rqos.history().depth = 64;
        rqos.endpoint().history_memory_policy =
            eprosima::fastrtps::rtps::PREALLOCATED_WITH_REALLOC_MEMORY_MODE;
        e.listener = std::make_unique<RawReaderListener>(ros_topic, sample_cb, user);
        e.reader = sub->create_datareader(e.topic, rqos, e.listener.get(), StatusMask::all());
        if (!e.reader) {
            // note: e.topic is SDK-owned/cached (DDSParticipant::getOrCreateTopic stores it in
            // topics_ and exposes deleteTopic(name); the participant does not transfer ownership
            // here). Deleting it via participant->delete_topic would dangle the SDK cache, so it
            // is intentionally NOT deleted on this failure path — it is reused on retry.
            return CORA_BRIDGE_ERR_READER;
        }
        e.count = 1;
        ctx->relays.emplace(dds_topic, std::move(e));
        return CORA_BRIDGE_OK;
    } catch (...) {
        return CORA_BRIDGE_ERR_READER;
    }
}

int32_t cora_bridge_relay_unsubscribe(cora_bridge_ctx_t* ctx, const char* ros_topic) {
    // extern "C": best-effort; contain exceptions and report OK (refcount/erase is idempotent).
    try {
        if (!ctx || !ros_topic)
            return CORA_BRIDGE_ERR_NULL;
        const std::string dds_topic = ros_to_dds(ros_topic);
        auto& sdk = framework::dds::DDSParticipant::instance();
        auto* sub = sdk.subscriber();
        std::lock_guard<std::mutex> g(ctx->mu);
        auto it = ctx->relays.find(dds_topic);
        if (it == ctx->relays.end())
            return CORA_BRIDGE_OK;
        if (--it->second.count > 0)
            return CORA_BRIDGE_OK;
        // note: only the reader is deleted; the topic/registered type are SDK-cached and reused,
        // so they are intentionally not torn down per-unsubscribe (freed by sdk.shutdown()).
        if (it->second.reader) {
            it->second.reader->set_listener(nullptr);
            if (sub)
                sub->delete_datareader(it->second.reader);
        }
        ctx->relays.erase(it);
        return CORA_BRIDGE_OK;
    } catch (...) {
        return CORA_BRIDGE_OK;
    }
}

int32_t cora_bridge_request_idr(cora_bridge_ctx_t* ctx, const char* target, uint32_t timeout_ms) {
    // extern "C": contain everything; the heavy lifting is in idr_rpc.cpp.
    try {
        if (!ctx)
            return CORA_BRIDGE_ERR_NULL;
        std::lock_guard<std::mutex> g(ctx->idr_mu);
        if (!ctx->idr_client) {
            ctx->idr_client = cora_idr_client_create();
            if (!ctx->idr_client)
                return CORA_BRIDGE_ERR_IDR_FAILED;
        }
        return cora_idr_client_call(ctx->idr_client, target, timeout_ms);
    } catch (...) {
        return CORA_BRIDGE_ERR_IDR_FAILED;
    }
}

int32_t cora_bridge_publish_recorder_state(cora_bridge_ctx_t* ctx, const char* state) {
    // extern "C": DDS entity creation / write can throw; contain everything.
    try {
        if (!ctx || !state)
            return CORA_BRIDGE_ERR_NULL;
        auto& sdk = framework::dds::DDSParticipant::instance();
        auto* dp = sdk.participant();
        auto* pub = sdk.publisher();
        if (!dp || !pub)
            return CORA_BRIDGE_ERR_DDS_INIT;

        std::lock_guard<std::mutex> g(ctx->recorder_mu);
        // Lazily create the writer on first use so bridge startup does not pay
        // DDS entity-creation cost when episode-state publishing is unused.
        if (!ctx->recorder_writer) {
            ctx->recorder_ts = TypeSupport(new std_msgs::msg::StringPubSubType());
            if (ctx->recorder_ts.register_type(dp) !=
                eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK)
                return CORA_BRIDGE_ERR_WRITER;
            ctx->recorder_topic =
                sdk.getOrCreateTopic("rt/web_recorder/states", ctx->recorder_ts.get_type_name());
            if (!ctx->recorder_topic)
                return CORA_BRIDGE_ERR_WRITER;
            // RELIABLE + TRANSIENT_LOCAL + KEEP_LAST(1): a Cora subscriber that
            // joins after Rollio still latches the current recorder state.
            auto qos = framework::dds::QoSConfig::durableQoS();
            qos.history_depth = 1;
            ctx->recorder_writer = pub->create_datawriter(ctx->recorder_topic, qos.toWriterQos());
            if (!ctx->recorder_writer)
                return CORA_BRIDGE_ERR_WRITER;
        }

        std_msgs::msg::String message;
        message.data(state);
        return ctx->recorder_writer->write(&message) ? CORA_BRIDGE_OK : CORA_BRIDGE_ERR_WRITER;
    } catch (...) {
        return CORA_BRIDGE_ERR_WRITER;
    }
}
