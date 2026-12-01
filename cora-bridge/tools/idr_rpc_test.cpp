// Standalone probe for the cora camera IDR-request RPC.
//
// Mirrors send_camera_idr_rpc_demo.py in C++ against the cora SDK so we can
// verify the `camera/idr/request` RPC (control_msgs/DeviceControlRequest ->
// DeviceControlResponse, value="idr_request") before wiring it into the bridge.
//
// Build on the robot (has /opt/cora):
//   g++ -std=c++17 idr_rpc_test.cpp -o /root/idr-test \
//       -I/opt/cora/include \
//       -L/opt/cora/lib -lcora_framework -lfastrtps -lfastcdr \
//       -Wl,-rpath,/opt/cora/lib
//   LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib /root/idr-test --domain-id 0

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#include <cora/dds/dds_participant.h>
#include <cora/dds/generated/control_msgs/msg/device_control.h>
#include <cora/dds/generated/control_msgs/msg/device_controlPubSubTypes.h>
#include <cora/rpc_channel.h>

namespace {
constexpr char kService[] = "camera/idr/request";
constexpr char kIdrValue[] = "idr_request";
}  // namespace

int main(int argc, char** argv) {
    int domain_id = 0;
    int timeout_ms = 3000;
    double endpoint_timeout_s = 10.0;
    std::string participant = "manual_idr_rpc_cpp";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--domain-id" && i + 1 < argc) domain_id = std::atoi(argv[++i]);
        else if (a == "--timeout-ms" && i + 1 < argc) timeout_ms = std::atoi(argv[++i]);
        else if (a == "--participant" && i + 1 < argc) participant = argv[++i];
    }

    framework::dds::DDSConfig cfg;
    cfg.domain_id = domain_id;
    cfg.participant_name = participant;
    cfg.use_shared_memory = true;
    cfg.use_udp = true;
    auto& sdk = framework::dds::DDSParticipant::instance();
    if (!sdk.isInitialized() && !sdk.initialize(cfg)) {
        std::cerr << "ERROR: DDS participant init failed (domain " << domain_id << ")\n";
        return 1;
    }
    std::cout << "participant initialized domain=" << domain_id << " name=" << participant << "\n";

    using Client = framework::RPCClient<control_msgs::msg::DeviceControlRequest,
                                        control_msgs::msg::DeviceControlResponse,
                                        control_msgs::msg::DeviceControlRequestPubSubType,
                                        control_msgs::msg::DeviceControlResponsePubSubType>;
    Client client(kService, timeout_ms);

    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(static_cast<int>(endpoint_timeout_s * 1000));
    while (client.matchedServers() == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    std::cout << "matched_servers " << client.matchedServers() << std::endl;
    if (client.matchedServers() == 0) {
        std::cerr << "ERROR: no matched " << kService << " RPC server" << std::endl;
        std::cout.flush();
        std::_Exit(2);
    }

    control_msgs::msg::DeviceControlRequest req;
    req.target("");
    req.action("set");
    req.value(kIdrValue);

    auto resp = client.call(req, timeout_ms);
    if (!resp) {
        std::cerr << "ERROR: RPC call timed out / no response" << std::endl;
        std::cout.flush();
        std::_Exit(3);
    }
    std::cout << "success = " << (resp->success() ? "true" : "false") << std::endl;
    std::cout << "value   = " << resp->value() << std::endl;
    std::cout << "reason  = " << resp->reason() << std::endl;
    int code = resp->success() ? 0 : 2;
    std::cout.flush();
    // The cora SDK RPCClient / participant teardown segfaults at static
    // destruction in this standalone harness; skip destructors — we only need
    // the RPC round-trip result.
    std::_Exit(code);
}
