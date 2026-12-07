# Sending PTC Commands 
This document describes how to send PTC commands to the LiDAR through the SDK in order to retrieve LiDAR information or configure its parameters.

## Preparation
In [ptc_tool.cc](../tool_ptc/ptc_tool.cc), uncomment the `#define` for each section you want to include,
or leave it commented to disable that section:

```cpp
#define SET_NET
#define SET_DES_IP_AND_PORT
// #define SET_RETURN_MODE
// #define SET_SYNC_ANGLE
// #define SET_STANDBY_MODE
// #define SET_SPIN_SPEED
// #define DEFINE_YOURSELF
```

- Enabled sections ask whether to modify their setting at runtime.
- Enter `y` to configure or `n` to skip. Prompts show default values, and pressing Enter uses the default.
- The selected settings are applied only after a final confirmation.
- Press Ctrl+C before applying to exit without changing settings.

## Steps
### 1 Compilation
In the `HesaiLidar_SDK_2.0` folder, open a terminal and execute the following commands:
```bash
cd HesaiLidar_SDK_2.0/tool_ptc
mkdir build
cd build
cmake ..
make
```

### 2 Run
After successful compilation, run the generated executable file `ptc_tool` inside the `build` directory.

Run with the **LiDAR's IP address** and an optional **PTC communication port**
(default `9347`):

```bash
./ptc_tool 192.168.1.201 9347
```

If the connection fails, check the host network configuration and enter the
device IP address and PTC port when prompted. The tool retries once and exits
if the second connection fails.

## Reference

#### 1 Setting Destination IP
Set the destination IP address and related ports:
```cpp
std::string destination_ip = "255.255.255.255";  // Set to unicast, multicast, or broadcast
uint16_t udp_port = 2368;  // Set UDP port
uint16_t gps_udp_port = 10110;  // Set GPS UDP port
```
The following log indicates that the parameters were successfully set:
```log
SetDesIpandPort succeeded!
```

#### 2 Setting Network Configuration
Configure IP address, subnet mask, gateway, and VLAN:
```cpp
std::string net_IP = "192.168.1.201";  // Set LiDAR IP
std::string net_mask = "255.255.255.0";  // Set subnet mask
std::string net_getway = "192.168.1.1";  // Set gateway
uint8_t vlan_flag = 0;  // VLAN flag, 0 means not set, 1 means set
uint16_t vlan_ID = 0;  // Set VLAN ID
```
The following log indicates that the parameters were successfully set:
```log
SetNet succeeded!
```
> Note: Running this command may terminate the program. You will need to reconfigure your network with the new LiDAR IP before proceeding with further operations.

#### 3 Getting Correction File
In [ptc_tool.cc](../tool_ptc/ptc_tool.cc), use the `DEFINE_YOURSELF` macro and add saving logic. This will generate a calibration file named `correction.dat` in the `build` directory:
```cpp
#ifdef DEFINE_YOURSELF
    u8Array_t dataIn;       
    u8Array_t dataOut;      
    uint8_t ptc_cmd = 0x05;

    int ret = -1;
    ret = ptc_client_->QueryCommand(dataIn, dataOut, ptc_cmd);
    if (ret == 0) {
        LogInfo("GetCorrectionInfo succeeded!");
        // Save to a file, e.g., correction.dat
        FILE* fp = fopen("correction.dat", "wb");
        if (fp != nullptr) {
            fwrite(dataOut.data(), 1, dataOut.size(), fp);
            fclose(fp);
            LogInfo("Saved correction data to correction");
        } else {
            LogInfo("Failed to open file for writing correction data!");
        }
    } else {
        LogWarning("GetCorrectionInfo failed!");
    }
#endif
```

#### 4 Adding Custom Commands Based on PTC Protocol
In [ptc_tool.cc](../tool_ptc/ptc_tool.cc), define and use `DEFINE_YOURSELF`

```cpp
#ifdef DEFINE_YOURSELF
    u8Array_t dataIn;       // Payload data, as defined by the PTC protocol. For extended commands, it also includes the extended command itself.
    u8Array_t dataOut;      // Response data, excluding header information, only contains payload data.
    uint8_t ptc_cmd = 0x05; // PTC command. For extended commands, it should be set to 0xFF uniformly.

    int ret = -1;
    ret = ptc_client_->QueryCommand(dataIn, dataOut, ptc_cmd);
    if (ret == 0) {
        LogInfo("Define yourself succeeded");
    } else {
        LogWarning("Define yourself failed! return_code: %d", ptc_client_->ret_code_); // If ret_code_ is positive, it represents an error code returned by PTC. If negative, it indicates some unexpected error. Refer to the code for details.
    }
#endif

```