#include "hs_com.h"
#include "logger.h"
#include "ptc_client.h"
#include <chrono>
#include <csignal>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>
using namespace hesai::lidar;

#define SET_NET
#define SET_DES_IP_AND_PORT
// #define SET_RETURN_MODE
// #define SET_SYNC_ANGLE
// #define SET_STANDBY_MODE
// #define SET_SPIN_SPEED
// #define DEFINE_YOURSELF

namespace {

volatile std::sig_atomic_t g_interrupted{0};

struct NetworkConfiguration {
  std::string ip;
  std::string subnet_mask;
  std::string gateway;
  std::uint8_t vlan_flag{};
  std::uint16_t vlan_id{};
};

struct DestinationConfiguration {
  std::string ip;
  std::uint16_t udp_port{};
  std::uint16_t gps_udp_port{};
};

void HandleInterrupt(int) { g_interrupted = 1; }

bool WasInterrupted() { return g_interrupted != 0; }

bool AskYesNo(const std::string &feature_name) {
  while (true) {
    if (WasInterrupted()) {
      return false;
    }
    std::cout << "Modify " << feature_name << "? [y/N]: " << std::flush;
    std::string answer;
    if (!std::getline(std::cin, answer) || WasInterrupted()) {
      return false;
    }
    if (answer.empty() || answer == "n" || answer == "N") {
      return false;
    }
    if (answer == "y" || answer == "Y") {
      return true;
    }
    std::cout << "Please enter y or n.\n";
  }
}

bool AskApplyConfirmation() {
  while (true) {
    if (WasInterrupted()) {
      return false;
    }
    std::cout << "Apply the selected configuration? [y/N]: " << std::flush;
    std::string answer;
    if (!std::getline(std::cin, answer) || WasInterrupted()) {
      return false;
    }
    if (answer.empty() || answer == "n" || answer == "N") {
      return false;
    }
    if (answer == "y" || answer == "Y") {
      return true;
    }
    std::cout << "Please enter y or n.\n";
  }
}

std::string AskString(const std::string &prompt,
                      const std::string &default_value) {
  if (WasInterrupted()) {
    return default_value;
  }
  std::cout << prompt << " [" << default_value << "]: " << std::flush;
  std::string value;
  if (!std::getline(std::cin, value) || value.empty() || WasInterrupted()) {
    return default_value;
  }
  return value;
}

std::uint32_t AskNumber(const std::string &prompt,
                        const std::uint32_t default_value,
                        const std::uint32_t maximum) {
  while (true) {
    if (WasInterrupted()) {
      return default_value;
    }
    std::cout << prompt << " [" << default_value << "]: " << std::flush;
    std::string input;
    if (!std::getline(std::cin, input) || input.empty() || WasInterrupted()) {
      return default_value;
    }
    std::istringstream parser{input};
    std::uint32_t value{};
    if (char trailing_character{}; (parser >> value) &&
                                   !(parser >> trailing_character) &&
                                   value <= maximum) {
      return value;
    }
    std::cout << "Please enter a number from 0 to " << maximum << ".\n";
  }
}

bool ParsePort(const std::string &text, std::uint16_t &port) {
  std::istringstream parser{text};
  std::uint32_t value{};
  if (char trailing_character{};
      !(parser >> value) || (parser >> trailing_character) || value == 0u ||
      value > std::numeric_limits<std::uint16_t>::max()) {
    return false;
  }
  port = static_cast<std::uint16_t>(value);
  return true;
}

} // namespace

int main(const int argc, char **argv) {
  if (std::signal(SIGINT, HandleInterrupt) == SIG_ERR) {
    std::cerr << "Failed to install the Ctrl+C handler." << std::endl;
    return 1;
  }
  if (argc != 2 and argc != 3) {
    std::cerr << "Usage: " << argv[0] << " <device_ip_address> [ptc_port]"
              << std::endl;
    return 1;
  }

  Logger::GetInstance().setLogTargetRule(LOGTARGET::HESAI_LOG_TARGET_CONSOLE);
  Logger::GetInstance().setLogLevelRule(
      LOGLEVEL::HESAI_LOG_INFO | LOGLEVEL::HESAI_LOG_WARNING |
      LOGLEVEL::HESAI_LOG_ERROR | LOGLEVEL::HESAI_LOG_FATAL);

  std::string device_ip_address{argv[1]};
  constexpr std::uint16_t DEFAULT_PTC_PORT{9347u};
  std::uint16_t ptc_port{DEFAULT_PTC_PORT};
  if (argc == 3 and not ParsePort(argv[2], ptc_port)) {
    std::cerr << "Invalid PTC port: " << argv[2] << std::endl;
    return 1;
  }

  if (WasInterrupted()) {
    std::cout << "\nInterrupted; no configuration was changed.\n";
    return 130;
  }

  std::unique_ptr<PtcClient> ptc_client;
  for (auto attempt{0u}; attempt < 2u; ++attempt) {
    ptc_client = std::make_unique<PtcClient>(
        device_ip_address, ptc_port, false, PtcMode::tcp, 1, "", "", "", 500,
        500, 3.0f);
    LogInfo("Waiting for the client to be ready");
    const auto connection_deadline{std::chrono::steady_clock::now() +
                                   std::chrono::seconds(5)};
    while (not ptc_client->IsOpen() and
           std::chrono::steady_clock::now() < connection_deadline and
           not WasInterrupted()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (WasInterrupted()) {
      std::cout << "\nInterrupted; no configuration was changed.\n";
      return 130;
    }
    if (ptc_client->IsOpen()) {
      break;
    }
    LogError("Failed to connect to the LiDAR at %s:%u",
             device_ip_address.c_str(), static_cast<unsigned int>(ptc_port));
    ptc_client.reset();
    if (attempt == 1u) {
      return 1;
    }
    std::cout << "Check the host network configuration. The default device "
                 "address is 192.168.1.201 on subnet 255.255.255.0.\n";
    device_ip_address = AskString("Device IP address", device_ip_address);
    if (WasInterrupted()) {
      std::cout << "\nInterrupted; no configuration was changed.\n";
      return 130;
    }
    if (not std::cin) {
      std::cerr << "Failed to read the device IP address.\n";
      return 1;
    }
    while (true) {
      const auto port_text{AskString("PTC port", std::to_string(ptc_port))};
      if (WasInterrupted()) {
        std::cout << "\nInterrupted; no configuration was changed.\n";
        return 130;
      }
      if (not std::cin) {
        std::cerr << "Failed to read the PTC port.\n";
        return 1;
      }
      if (ParsePort(port_text, ptc_port)) {
        break;
      }
      std::cerr << "Invalid PTC port: " << port_text << '\n';
    }
  }
  LogInfo("Client is ready");

  std::optional<NetworkConfiguration> network_configuration;
  std::optional<DestinationConfiguration> destination_configuration;
  std::optional<std::uint8_t> return_mode;
  std::optional<std::pair<std::uint8_t, std::uint16_t>> sync_angle;
  std::optional<std::uint32_t> standby_mode;
  std::optional<std::uint32_t> spin_speed;
  bool run_calibration_query{false};

#ifdef SET_NET
  if (AskYesNo("network settings")) {
    network_configuration = NetworkConfiguration{
        AskString("Device IP address", "192.168.1.201"),
        AskString("Subnet mask", "255.255.255.0"),
        AskString("Gateway", "192.168.1.1"),
        static_cast<std::uint8_t>(AskNumber("VLAN enabled (0 or 1)", 0u, 1u)),
        static_cast<std::uint16_t>(AskNumber(
            "VLAN ID", 0u, std::numeric_limits<std::uint16_t>::max()))};
  }
#endif
#ifdef SET_DES_IP_AND_PORT
  if (!WasInterrupted() && AskYesNo("destination IP and UDP ports")) {
    destination_configuration = DestinationConfiguration{
        AskString("Destination IP address", "255.255.255.255"),
        static_cast<std::uint16_t>(AskNumber(
            "UDP port", 2368u, std::numeric_limits<std::uint16_t>::max())),
        static_cast<std::uint16_t>(
            AskNumber("GPS UDP port", 10110u,
                      std::numeric_limits<std::uint16_t>::max()))};
  }
#endif
#ifdef SET_RETURN_MODE
  if (!WasInterrupted() && AskYesNo("return mode")) {
    return_mode = static_cast<std::uint8_t>(
        AskNumber("Return mode", 1u, std::numeric_limits<std::uint8_t>::max()));
  }
#endif
#ifdef SET_SYNC_ANGLE
  if (!WasInterrupted() && AskYesNo("sync angle")) {
    sync_angle = std::pair{
        static_cast<std::uint8_t>(
            AskNumber("Enable sync angle (0 or 1)", 1u, 1u)),
        static_cast<std::uint16_t>(AskNumber(
            "Sync angle", 20u, std::numeric_limits<std::uint16_t>::max()))};
  }
#endif
#ifdef SET_STANDBY_MODE
  if (!WasInterrupted() && AskYesNo("standby mode")) {
    standby_mode = AskNumber("Standby mode", 0u,
                             std::numeric_limits<std::uint32_t>::max());
  }
#endif
#ifdef SET_SPIN_SPEED
  if (!WasInterrupted() && AskYesNo("spin speed")) {
    spin_speed = AskNumber("Spin speed", 1200u,
                           std::numeric_limits<std::uint32_t>::max());
  }
#endif
#ifdef DEFINE_YOURSELF
  if (!WasInterrupted() && AskYesNo("the example calibration query")) {
    run_calibration_query = true;
  }
#endif

  if (WasInterrupted()) {
    std::cout << "\nInterrupted; no configuration was changed.\n";
    return 130;
  }

  const bool has_configuration{
      network_configuration.has_value() ||
      destination_configuration.has_value() || return_mode.has_value() ||
      sync_angle.has_value() || standby_mode.has_value() ||
      spin_speed.has_value()};
  if (has_configuration && !AskApplyConfirmation()) {
    if (WasInterrupted()) {
      std::cout << "\nInterrupted; no configuration was changed.\n";
      return 130;
    }
    std::cout << "Configuration skipped; no settings were changed.\n";
    return 0;
  }
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; no configuration was changed.\n";
    return 130;
  }

#ifdef SET_NET
  if (network_configuration.has_value()) {
    if (!ptc_client->SetNet(
            network_configuration->ip, network_configuration->subnet_mask,
            network_configuration->gateway, network_configuration->vlan_flag,
            network_configuration->vlan_id)) {
      LogError("SetNet failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetNet succeeded");
    }
  }
#endif
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; remaining changes were cancelled.\n";
    return 130;
  }
#ifdef SET_DES_IP_AND_PORT
  if (destination_configuration.has_value()) {
    if (!ptc_client->SetDesIpandPort(destination_configuration->ip,
                                     destination_configuration->udp_port,
                                     destination_configuration->gps_udp_port)) {
      LogError("SetDesIpandPort failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetDesIpandPort succeeded");
    }
  }
#endif
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; remaining changes were cancelled.\n";
    return 130;
  }
#ifdef SET_RETURN_MODE
  if (return_mode.has_value()) {
    if (!ptc_client->SetReturnMode(*return_mode)) {
      LogError("SetReturnMode failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetReturnMode succeeded");
    }
  }
#endif
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; remaining changes were cancelled.\n";
    return 130;
  }
#ifdef SET_SYNC_ANGLE
  if (sync_angle.has_value()) {
    if (!ptc_client->SetSyncAngle(sync_angle->first, sync_angle->second)) {
      LogError("SetSyncAngle failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetSyncAngle succeeded");
    }
  }
#endif
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; remaining changes were cancelled.\n";
    return 130;
  }
#ifdef SET_STANDBY_MODE
  if (standby_mode.has_value()) {
    if (!ptc_client->SetStandbyMode(*standby_mode)) {
      LogError("SetStandbyMode failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetStandbyMode succeeded");
    }
  }
#endif
  if (WasInterrupted()) {
    std::cout << "\nInterrupted; remaining changes were cancelled.\n";
    return 130;
  }
#ifdef SET_SPIN_SPEED
  if (spin_speed.has_value()) {
    if (!ptc_client->SetSpinSpeed(*spin_speed)) {
      LogError("SetSpinSpeed failed! Please make sure your input is valid, "
               "return_code: %d",
               ptc_client->ret_code_);
    } else {
      LogInfo("SetSpinSpeed succeeded");
    }
  }
#endif

#ifdef DEFINE_YOURSELF
  if (!WasInterrupted() && run_calibration_query) {
    u8Array_t data_in; // load data, filled in as command, for example, is empty
                       // when you want to get the correction file
    u8Array_t data_out; // response load data, for example, is correction file
                        // data when you want to get the correction file
    constexpr std::uint8_t ptc_command{
        0x05u}; // ptc command, for example, 0x05 is GetLidarCalibration
    if (const int result{
            ptc_client->QueryCommand(data_in, data_out, ptc_command)};
        result == 0) {
      LogInfo("Define yourself succeeded");
    } else {
      LogWarning(
          "Define yourself failed! return_code: %d",
          ptc_client
              ->ret_code_); // if ret_code_ is a positive number, it represents
                            // an error code returned by PTC, or if it is a
                            // negative number, it indicates some unexpected
                            // errors. Please refer to the code for details.
    }
  }
#endif

  return 0;
}
