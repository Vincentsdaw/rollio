// Isolated translation unit for the cora camera IDR-request RPC.
//
// The cora `rpc_channel.h` / generated `control_msgs` headers pull in a
// Fast-DDS include chain that does not co-compile with bridge.cpp's own
// Fast-DDS includes (a RemoteLocators.hpp log-category clash). Keeping the
// RPCClient in its own TU — exactly like the standalone tools/idr_rpc_test.cpp
// that builds cleanly — sidesteps the conflict. bridge.cpp reaches it through
// the two opaque extern "C" entry points below.

#include <chrono>
#include <string>
#include <thread>

#include <cora/dds/generated/control_msgs/msg/device_control.h>
#include <cora/dds/generated/control_msgs/msg/device_controlPubSubTypes.h>
#include <cora/rpc_channel.h>

#include "cora_bridge.h"

namespace {
using IdrClient = framework::RPCClient<control_msgs::msg::DeviceControlRequest,
                                       control_msgs::msg::DeviceControlResponse,
                                       control_msgs::msg::DeviceControlRequestPubSubType,
                                       control_msgs::msg::DeviceControlResponsePubSubType>;
}  // namespace

// Create an RPCClient on the (already-initialized) bridge DDS participant for
// the `camera/idr/request` service. Returns an opaque handle, or nullptr on
// failure. Leaked at process exit — the bridge keeps it for its lifetime.
extern "C" void* cora_idr_client_create() {
    try {
        return new IdrClient("camera/idr/request", 2000);
    } catch (...) {
        return nullptr;
    }
}

// Wait (bounded by timeout_ms) for the IDR RPC server to match, then send
// DeviceControlRequest{target, action:"set", value:"idr_request"}. Returns
// CORA_BRIDGE_OK on success, CORA_BRIDGE_ERR_IDR_NO_SERVER if no server
// matched, CORA_BRIDGE_ERR_IDR_FAILED on RPC failure / timeout.
extern "C" int32_t cora_idr_client_call(void* client_ptr, const char* target, uint32_t timeout_ms) {
    try {
        if (!client_ptr)
            return CORA_BRIDGE_ERR_IDR_FAILED;
        auto* client = static_cast<IdrClient*>(client_ptr);

        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (client->matchedServers() == 0 && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (client->matchedServers() == 0)
            return CORA_BRIDGE_ERR_IDR_NO_SERVER;

        control_msgs::msg::DeviceControlRequest req;
        req.target(target ? std::string(target) : std::string());
        req.action("set");
        req.value("idr_request");
        auto resp = client->call(req, static_cast<int>(timeout_ms));
        if (!resp)
            return CORA_BRIDGE_ERR_IDR_FAILED;
        return resp->success() ? CORA_BRIDGE_OK : CORA_BRIDGE_ERR_IDR_FAILED;
    } catch (...) {
        return CORA_BRIDGE_ERR_IDR_FAILED;
    }
}
