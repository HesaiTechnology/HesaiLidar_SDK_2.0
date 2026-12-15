// Checks that PcapSource finds the UDP payload of a capture no matter how the
// file states its link-layer type:
//   * classic pcap written in the host byte order,
//   * classic pcap written in the opposite byte order (the link type in the
//     file header is byte-swapped, like every other header field),
//   * pcapng whose Interface Description Block has options,
//   * pcapng whose Interface Description Block has no options (20 bytes).
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "pcap_source.h"

namespace {

using Bytes = std::vector<uint8_t>;

constexpr uint32_t kLinkTypeEthernet = 1;
constexpr uint32_t kLinkTypeLinuxSll = 113;

void PutU16(Bytes& out, uint16_t value, bool big_endian) {
  if (big_endian) {
    out.push_back(static_cast<uint8_t>(value >> 8));
    out.push_back(static_cast<uint8_t>(value));
  } else {
    out.push_back(static_cast<uint8_t>(value));
    out.push_back(static_cast<uint8_t>(value >> 8));
  }
}

void PutU32(Bytes& out, uint32_t value, bool big_endian) {
  for (int i = 0; i < 4; i++) {
    const int shift = big_endian ? 24 - 8 * i : 8 * i;
    out.push_back(static_cast<uint8_t>(value >> shift));
  }
}

bool HostIsBigEndian() {
  const uint16_t probe = 1;
  uint8_t first_byte = 0;
  std::memcpy(&first_byte, &probe, 1);
  return first_byte == 0;
}

Bytes Payload() {
  Bytes payload;
  for (uint8_t i = 0; i < 32; i++) payload.push_back(static_cast<uint8_t>(0xA0 + i));
  return payload;
}

// IPv4 + UDP headers (network byte order) followed by the payload.
Bytes Ipv4Udp(const Bytes& payload) {
  Bytes out;
  const uint16_t udp_len = static_cast<uint16_t>(8 + payload.size());
  out.push_back(0x45);                       // version 4, header length 5 words
  out.push_back(0);                          // type of service
  PutU16(out, static_cast<uint16_t>(20 + udp_len), true);
  PutU16(out, 0, true);                      // identification
  PutU16(out, 0x4000, true);                 // don't fragment
  out.push_back(64);                         // time to live
  out.push_back(17);                         // UDP
  PutU16(out, 0, true);                      // checksum, not verified by the reader
  PutU32(out, 0xC0A801C9, true);             // 192.168.1.201
  PutU32(out, 0xC0A80164, true);             // 192.168.1.100
  PutU16(out, 10000, true);                  // source port
  PutU16(out, 2368, true);                   // destination port
  PutU16(out, udp_len, true);
  PutU16(out, 0, true);                      // checksum
  out.insert(out.end(), payload.begin(), payload.end());
  return out;
}

Bytes EthernetFrame(const Bytes& payload) {
  Bytes out(12, 0x11);                       // destination and source MAC
  PutU16(out, 0x0800, true);                 // IPv4
  const Bytes ip = Ipv4Udp(payload);
  out.insert(out.end(), ip.begin(), ip.end());
  return out;
}

// Linux cooked capture v1 (what `tcpdump -i any` records).
Bytes LinuxSllFrame(const Bytes& payload) {
  Bytes out;
  PutU16(out, 0, true);                      // packet type: sent to us
  PutU16(out, 1, true);                      // ARPHRD_ETHER
  PutU16(out, 6, true);                      // address length
  for (int i = 0; i < 8; i++) out.push_back(0x22);
  PutU16(out, 0x0800, true);                 // IPv4
  const Bytes ip = Ipv4Udp(payload);
  out.insert(out.end(), ip.begin(), ip.end());
  return out;
}

Bytes ClassicPcap(uint32_t magic, bool big_endian, uint32_t link_type, const Bytes& frame) {
  Bytes out;
  PutU32(out, magic, big_endian);
  PutU16(out, 2, big_endian);
  PutU16(out, 4, big_endian);
  PutU32(out, 0, big_endian);                // thiszone
  PutU32(out, 0, big_endian);                // sigfigs
  PutU32(out, 262144, big_endian);           // snaplen
  PutU32(out, link_type, big_endian);
  PutU32(out, 1700000000, big_endian);       // ts_sec
  PutU32(out, 1, big_endian);                // ts_usec
  PutU32(out, static_cast<uint32_t>(frame.size()), big_endian);
  PutU32(out, static_cast<uint32_t>(frame.size()), big_endian);
  out.insert(out.end(), frame.begin(), frame.end());
  return out;
}

Bytes Pcapng(uint16_t link_type, bool idb_with_options, const Bytes& frame) {
  const bool be = HostIsBigEndian();         // the reader handles host-order pcapng
  Bytes out;
  // Section Header Block
  PutU32(out, 0x0A0D0D0A, be);
  PutU32(out, 28, be);
  PutU32(out, 0x1A2B3C4D, be);
  PutU16(out, 1, be);
  PutU16(out, 0, be);
  PutU32(out, 0xFFFFFFFF, be);
  PutU32(out, 0xFFFFFFFF, be);
  PutU32(out, 28, be);
  // Interface Description Block
  const uint32_t idb_len = idb_with_options ? 32 : 20;
  PutU32(out, 1, be);
  PutU32(out, idb_len, be);
  PutU16(out, link_type, be);
  PutU16(out, 0, be);                        // reserved
  PutU32(out, 262144, be);                   // snaplen
  if (idb_with_options) {
    PutU16(out, 9, be);                      // if_tsresol
    PutU16(out, 1, be);
    out.push_back(6);                        // microseconds
    out.push_back(0); out.push_back(0); out.push_back(0);
    PutU16(out, 0, be);                      // opt_endofopt
    PutU16(out, 0, be);
  }
  PutU32(out, idb_len, be);
  // Enhanced Packet Block
  const uint32_t padded = (static_cast<uint32_t>(frame.size()) + 3u) & ~3u;
  const uint32_t epb_len = 32 + padded;
  PutU32(out, 6, be);
  PutU32(out, epb_len, be);
  PutU32(out, 0, be);                        // interface id
  PutU32(out, 0, be);                        // timestamp high
  PutU32(out, 1, be);                        // timestamp low
  PutU32(out, static_cast<uint32_t>(frame.size()), be);
  PutU32(out, static_cast<uint32_t>(frame.size()), be);
  out.insert(out.end(), frame.begin(), frame.end());
  out.resize(out.size() + (padded - frame.size()), 0);
  PutU32(out, epb_len, be);
  return out;
}

// Returns true when PcapSource hands exactly one UDP payload, equal to
// `expected`, to its callback.
bool ReadsPayload(const std::string& name, const Bytes& file, const Bytes& expected) {
  using namespace hesai::lidar;
  const auto unique_id = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto path = std::filesystem::temp_directory_path() /
      ("hesai_pcap_link_type_test_" + std::to_string(unique_id) + "_" + name);
  {
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
    if (!out) {
      std::cerr << name << ": could not write the temporary capture\n";
      return false;
    }
  }

  int packets = 0;
  bool payload_matches = false;
  bool opened = false;
  {
    // PcapSource holds large receive buffers, so keep it off the stack.
    auto source = std::make_unique<PcapSource>(path.string(), 0);
    opened = source->Open();
    if (opened) {
      source->callback([&](const uint8_t* data, uint32_t len) -> int {
        packets++;
        payload_matches = len == expected.size() && std::memcmp(data, expected.data(), len) == 0;
        return static_cast<int>(len);
      });
      // One call per block or record; a few spare calls reach the end of file.
      for (int i = 0; i < 16 && !source->is_pcap_end; i++) source->next();
    }
    source->Close();
  }

  std::error_code remove_error;
  std::filesystem::remove(path, remove_error);

  if (!opened) {
    std::cerr << name << ": the capture was not opened\n";
    return false;
  }
  if (packets != 1 || !payload_matches) {
    std::cerr << name << ": expected 1 UDP payload of " << expected.size()
              << " bytes, the callback ran " << packets << " time(s)"
              << (packets > 0 && !payload_matches ? " with different bytes" : "") << '\n';
    return false;
  }
  return true;
}

}  // namespace

int main() {
  const Bytes payload = Payload();
  const Bytes ethernet = EthernetFrame(payload);
  const Bytes sll = LinuxSllFrame(payload);
  const bool host_be = HostIsBigEndian();

  int failures = 0;
  auto check = [&](const std::string& name, const Bytes& file) {
    if (!ReadsPayload(name, file, payload)) failures++;
  };

  // Classic pcap: the same file content in both byte orders, for both timestamp precisions.
  check("pcap_host_order_usec.pcap", ClassicPcap(0xA1B2C3D4, host_be, kLinkTypeEthernet, ethernet));
  check("pcap_swapped_order_usec.pcap", ClassicPcap(0xA1B2C3D4, !host_be, kLinkTypeEthernet, ethernet));
  check("pcap_host_order_nsec.pcap", ClassicPcap(0xA1B23C4D, host_be, kLinkTypeEthernet, ethernet));
  check("pcap_swapped_order_nsec.pcap", ClassicPcap(0xA1B23C4D, !host_be, kLinkTypeEthernet, ethernet));
  check("pcap_swapped_order_linux_sll.pcap", ClassicPcap(0xA1B2C3D4, !host_be, kLinkTypeLinuxSll, sll));

  // pcapng: the link type comes from the Interface Description Block.
  check("pcapng_idb_options_ethernet.pcapng", Pcapng(kLinkTypeEthernet, true, ethernet));
  check("pcapng_idb_options_linux_sll.pcapng", Pcapng(kLinkTypeLinuxSll, true, sll));
  check("pcapng_idb_no_options_ethernet.pcapng", Pcapng(kLinkTypeEthernet, false, ethernet));
  check("pcapng_idb_no_options_linux_sll.pcapng", Pcapng(kLinkTypeLinuxSll, false, sll));

  if (failures != 0) {
    std::cerr << failures << " capture(s) were not read correctly\n";
    return 1;
  }
  return 0;
}
