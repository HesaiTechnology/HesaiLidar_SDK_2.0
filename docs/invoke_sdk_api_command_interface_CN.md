# 发送PTC指令 
本文档介绍了如何通过SDK向雷达发送PTC指令，获取雷达的信息或者设置雷达参数

## 准备
在 [ptc_tool.cc](../tool_ptc/ptc_tool.cc) 中，取消注释需要启用的 `#define`，
保留注释则禁用对应功能：

```cpp
#define SET_NET
#define SET_DES_IP_AND_PORT
// #define SET_RETURN_MODE
// #define SET_SYNC_ANGLE
// #define SET_STANDBY_MODE
// #define SET_SPIN_SPEED
// #define DEFINE_YOURSELF
```

- 启用的功能会在运行时询问是否修改对应配置。
- 输入 `y` 进行配置，输入 `n` 跳过。参数提示会显示默认值，直接按回车使用默认值。
- 选择的配置会在最终确认后才应用。
- 应用前按 Ctrl+C 可退出，且不会修改配置。

## 操作
### 1 编译
在HesaiLidar_SDK_2.0文件夹下，启动Terminal终端，执行以下指令。
```bash
cd HesaiLidar_SDK_2.0/tool_ptc
mkdir build
cd build
cmake ..
make
```

### 2 运行
成功编译后，在`build`文件夹下运行生成的`ptc_tool`可执行文件。

运行时需要指定 **雷达 IP 地址**，可选指定 **PTC 通讯端口**（默认为 `9347`）：

```bash
./ptc_tool 192.168.1.201 9347
```

如果连接失败，请检查主机网络配置，并根据提示输入雷达 IP 地址和 PTC 端口。
程序会重试一次；如果再次连接失败则退出。

## 参考
#### 1 设置雷达目的IP
设置目的IP和相关端口号
```cpp
std::string destination_ip = "255.255.255.255";  //可以按需设置为单播、组播、广播
uint16_t udp_port = 2368;  //设置udp端口
uint16_t gps_udp_port = 10110;  //设置gps端口
```
运行后终端有如下相关打印代表设置参数成功
```log
SetDesIpandPort succeeded!
```

#### 2 设置网络配置
设置 IP、子网掩码、网关和 VLAN：
```cpp
std::string net_IP = "192.168.1.201";  //设置雷达IP
std::string net_mask = "255.255.255.0";  //设置子网掩码
std::string net_getway = "192.168.1.1";  //设置网关
uint8_t vlan_flag = 0;  //设置VLAN标志，0表示不设置，1表示设置
uint16_t vlan_ID = 0;  //设置VLAN ID
```
运行后终端有如下相关打印代表设置参数成功
```log
SetNet succeeded!
```
> 注意：执行该命令后程序可能会终止。请先根据新的雷达 IP 重新配置主机网络，再继续进行后续操作。

#### 3 获取雷达角度校准文件
在 [ptc_tool.cc](../tool_ptc/ptc_tool.cc) 中启用 `DEFINE_YOURSELF` 并添加保存逻辑，会在 `build` 目录下生成名为 `correction.dat` 的校准文件：
```cpp
#ifdef DEFINE_YOURSELF
    u8Array_t dataIn;       
    u8Array_t dataOut;      
    uint8_t ptc_cmd = 0x05;

    int ret = -1;
    ret = ptc_client_->QueryCommand(dataIn, dataOut, ptc_cmd);
    if (ret == 0) {
        LogInfo("GetCorrectionInfo succeeded!");
        // 如果你想保存到文件，比如保存为correction.dat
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

#### 4 根据PTC协议添加需要的指令
在[ptc_tool.cc](../tool_ptc/ptc_tool.cc)中使用 `DEFINE_YOURSELF`

```cpp
#ifdef DEFINE_YOURSELF
    u8Array_t dataIn;       // 负载数据，为PTC协议定义的data数据部分，如果为扩展命令也包含扩展命令本身
    u8Array_t dataOut;      // 响应结果，不包含头部信息，只包含负载数据
    uint8_t ptc_cmd = 0x05; // PTC命令，如果为扩展命令，则统一为0xFF

    int ret = -1;
    ret = ptc_client_->QueryCommand(dataIn, dataOut, ptc_cmd);
    if (ret == 0) {
        LogInfo("Define yourself succeeded");
    } else {
        LogWarning("Define yourself failed! return_code: %d", ptc_client_->ret_code_); // ret_code_如果为正数，则为PTC返回的错误码，如果为负数，则是一些意外的错误，详见代码
    }
#endif

```