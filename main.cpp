#include "stark-sdk.h"
#include "param.h"

#include "dds/Publisher.h"
#include "dds/Subscription.h"
#include <unitree/idl/go2/MotorCmds_.hpp>
#include <unitree/idl/go2/MotorStates_.hpp>
#include <unitree/idl/std_msgs/msg/dds_.hpp>
#include <unitree/common/thread/recurrent_thread.hpp>

#include <iostream>
#include <csignal>
#include <chrono>
#include <thread>
#include <algorithm>
#include <atomic>
#include <filesystem>
#include <sstream>
#include <iomanip>

std::atomic<bool> running(true);
void signal_handler(int) { running = false; }

// Brainco Hand ID
constexpr uint8_t L_id = 0x7e;
constexpr uint8_t R_id = 0x7f;
constexpr uint32_t baudrate = 460800;

// ------------------ Utility ------------------
std::vector<std::string> getAvailableSerialPorts() {
    std::vector<std::string> ports;
    for (const auto& entry : std::filesystem::directory_iterator("/dev")) {
        std::string path = entry.path().string();
        if (path.rfind("/dev/ttyUSB", 0) == 0) ports.push_back(path);
    }
    spdlog::info("Available Serial Ports: {}", fmt::join(ports, ", "));
    return ports;
}


// Hand connection struct
struct HandConnection {
    DeviceHandler* handle{nullptr};
    DeviceInfo* info{nullptr};
    std::string port;
};

// Try connecting a hand on a given port
HandConnection try_connect_hand(const std::string& port, uint8_t slave_id) {
    HandConnection ret;
    ret.port = port;

    DeviceHandler* handle = modbus_open(port.c_str(), baudrate);
    if (!handle) {
        spdlog::warn("Failed to open {} port", port);
        return ret;
    }

    DeviceInfo* info = modbus_get_device_info(handle, slave_id);
    if (!info) {
        spdlog::warn("Failed to get device info from {} port", port);
        modbus_close(handle);
        return ret;
    }

    modbus_set_finger_unit_mode(handle, slave_id, FINGER_UNIT_MODE_NORMALIZED);

    // Enable tactile sensors if it's a touch version hand
    if (info->hardware_type == STARK_HARDWARE_TYPE_REVO2_TOUCH) {
        spdlog::info("Touch version hand detected, enabling tactile sensors...");
        modbus_enable_touch_sensor(handle, slave_id, 0x1F);  // Enable all 5 fingers (bits 0-4)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  // Wait for sensors to initialize
        spdlog::info("Tactile sensors enabled");
    }

    ret.handle = handle;
    ret.info = info;
    return ret;
}

// Find a hand from available ports given allowed SKUs
HandConnection find_hand(std::vector<std::string>& ports, uint8_t slave_id, const std::vector<SkuType>& allowed_skus, const std::string& hand_name) {
    for (const auto& port : ports) {
        spdlog::info("Trying port for {} hand from {} port", hand_name, port);
        auto conn = try_connect_hand(port, slave_id);
        if (!conn.handle) continue;

        if (std::find(allowed_skus.begin(), allowed_skus.end(), conn.info->sku_type) != allowed_skus.end()) {
            spdlog::info("{} hand bound to {} port", hand_name, port);
            ports.erase(std::remove(ports.begin(), ports.end(), port), ports.end());
            return conn;
        } else {
            modbus_close(conn.handle);
            spdlog::warn("Port {} is not {} hand (sku {}). Closed.", port, hand_name, (int)conn.info->sku_type);
        }
    }
    return {};
}

// ------------------ Hand Update Loop ------------------
void update_finger(DeviceHandler* handle, uint8_t slave_id,
                   unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>* lowcmd,
                   unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>* lowstate,
                   const std::string& ns) {
    uint16_t positions[6], speeds[6];

    for (int i = 0; i < 6; ++i) {
        positions[i] = static_cast<uint16_t>(std::clamp(lowcmd->msg_.cmds()[i].q(), 0.f, 1.f) * 1000.f);
        speeds[i]    = static_cast<uint16_t>(std::clamp(lowcmd->msg_.cmds()[i].dq(), 0.f, 1.f) * 1000.f);
    }

    // Write commands
    modbus_set_finger_positions_and_speeds(handle, slave_id, positions, speeds, 6);

    // Read status
    auto status = modbus_get_motor_status(handle, slave_id);
    if (!status) return;

    for (int i = 0; i < 6; ++i) {
        lowstate->msg_.states()[i].q()        = status->positions[i] / 1000.f;
        lowstate->msg_.states()[i].dq()       = status->speeds[i] / 1000.f;
        lowstate->msg_.states()[i].tau_est()  = status->currents[i] / 1000.f;

        // if (status->currents[i] > 800) {
        //     spdlog::warn("{} finger {} over current: {} mA", ns, i, status->currents[i]);
        // }
    }
    lowstate->unlockAndPublish();
    free_motor_status_data(status);
}

// Convert tactile data to JSON string for DDS publishing
std::string tactile_data_to_json(const TouchFingerData* tactile_data) {
    std::ostringstream json;
    json << std::fixed << std::setprecision(2);
    json << "{";
    json << "\"fingers\":[";
    
    for (int i = 0; i < 5; ++i) {
        if (i > 0) json << ",";
        const auto& item = tactile_data->items[i];
        json << "{";
        json << "\"normal_force\":[" << item.normal_force1 << "," << item.normal_force2 << "," << item.normal_force3 << "],";
        json << "\"tangential_force\":[" << item.tangential_force1 << "," << item.tangential_force2 << "," << item.tangential_force3 << "],";
        json << "\"tangential_direction\":[" << item.tangential_direction1 << "," << item.tangential_direction2 << "," << item.tangential_direction3 << "],";
        json << "\"self_proximity\":[" << item.self_proximity1 << "," << item.self_proximity2 << "],";
        json << "\"mutual_proximity\":" << item.mutual_proximity << ",";
        json << "\"status\":" << item.status;
        json << "}";
    }
    
    json << "]}";
    return json.str();
}

// Update tactile sensor data and publish to DDS
void update_tactile(DeviceHandler* handle, uint8_t slave_id,
                    unitree::robot::RealTimePublisher<std_msgs::msg::dds_::String_>* tactile_pub,
                    const std::string& ns) {
    // Read tactile sensor data
    TouchFingerData* tactile_data = modbus_get_touch_status(handle, slave_id);
    if (!tactile_data) return;

    // Convert to JSON and publish
    std::string json_str = tactile_data_to_json(tactile_data);
    tactile_pub->msg_.data() = json_str;
    tactile_pub->unlockAndPublish();

    // Free the allocated memory
    free_touch_finger_data(tactile_data);
}

// Worker thread for each hand
void hand_worker(DeviceHandler* handle, uint8_t slave_id, const std::string& ns, DeviceInfo* info) {
    spdlog::info("🚀 Starting worker for {} (slave {})", ns, (int)slave_id);

    // DDS setup
    auto lowcmd   = std::make_shared<unitree::robot::SubscriptionBase<unitree_go::msg::dds_::MotorCmds_>>("rt/brainco/" + ns + "/cmd");
    lowcmd->msg_.cmds().resize(6);
    for (auto& finger : lowcmd->msg_.cmds()) finger.dq() = 1.;

    auto lowstate = std::make_unique<unitree::robot::RealTimePublisher<unitree_go::msg::dds_::MotorStates_>>("rt/brainco/" + ns + "/state");
    lowstate->msg_.states().resize(6);

    // Tactile sensor DDS publisher (only for touch version)
    std::unique_ptr<unitree::robot::RealTimePublisher<std_msgs::msg::dds_::String_>> tactile_pub;
    bool has_tactile = false;
    if (info && info->hardware_type == STARK_HARDWARE_TYPE_REVO2_TOUCH) {
        tactile_pub = std::make_unique<unitree::robot::RealTimePublisher<std_msgs::msg::dds_::String_>>("rt/brainco/" + ns + "/tactile");
        has_tactile = true;
        spdlog::info("Tactile sensor publisher initialized for {} hand", ns);
    }

    int tactile_counter = 0;  // Counter to control tactile update frequency (update at ~20Hz, motor at 100Hz)

    while (running) {
        auto start_time = std::chrono::high_resolution_clock::now();
        
        // Update motor control and state (100Hz)
        update_finger(handle, slave_id, lowcmd.get(), lowstate.get(), ns);
        
        // Update tactile sensor data (20Hz, every 5 cycles)
        if (has_tactile && tactile_pub && (tactile_counter % 5 == 0)) {
            update_tactile(handle, slave_id, tactile_pub.get(), ns);
        }
        tactile_counter++;

        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::high_resolution_clock::now() - start_time).count();
        int sleep_us = 10000 - static_cast<int>(elapsed_us); // 100Hz
        if (sleep_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
    }

    spdlog::info("Worker for {} exiting (closing handle)", ns);
    if (handle) modbus_close(handle);
}

int main(int argc, char** argv) {
    signal(SIGINT, signal_handler);

    auto vm = param::helper(argc, argv);
    unitree::robot::ChannelFactory::Instance()->Init(0, vm["network_interface"].as<std::string>());

    init_cfg(StarkHardwareType::STARK_HARDWARE_TYPE_REVO2_BASIC,
             StarkProtocolType::STARK_PROTOCOL_TYPE_MODBUS,
             LogLevel::LOG_LEVEL_ERROR, 1024);

    std::vector<std::string> available_ports = getAvailableSerialPorts();
    if (available_ports.empty()) {
        spdlog::warn("No ttyUSB serial ports found.");
        return 0;
    }

    HandConnection left_conn  = find_hand(available_ports, L_id, {SkuType::SKU_TYPE_SMALL_LEFT, SkuType::SKU_TYPE_MEDIUM_LEFT}, "left");
    HandConnection right_conn = find_hand(available_ports, R_id, {SkuType::SKU_TYPE_SMALL_RIGHT, SkuType::SKU_TYPE_MEDIUM_RIGHT}, "right");

    std::thread left_thread, right_thread;
    if (left_conn.handle)  left_thread  = std::thread(hand_worker, left_conn.handle, L_id, "left", left_conn.info);
    if (right_conn.handle) right_thread = std::thread(hand_worker, right_conn.handle, R_id, "right", right_conn.info);

    if (left_thread.joinable())  left_thread.join();
    if (right_thread.joinable()) right_thread.join();

    spdlog::info("exit.");
    return 0;
}