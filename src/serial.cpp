#include <iostream>
#include <windows.h> 
#include <stdio.h>   
#include <stdint.h>  
#include <stdbool.h> 
#include <string.h> 

#include "mini_esp_wifi.h" // 定义了 wifi_promiscuous_pkt_t, wifi_promiscuous_pkt_type_t
#include "mini_wifi.h"     // 定义了 odid_message_process_pack, odid_wifi_receive_message_pack_nan_action_frame
#include "opendroneid.h"   // 定义了 ODID_UAS_Data, ODID_ID_SIZE
#include <chrono>          // For millis()

// --- 协议常量和状态机定义 ---
// 标志字节
#define START_COMMAND_BYTE 0xFE
#define END_COMMAND_BYTE   0xFF

// 用于存储接收数据的最大长度。
#define MAX_FRAME_DATA_LENGTH 2048

// 定义串口解析器的状态
typedef enum {
    WAITING_FOR_START,     // 等待接收开始命令字节
    READING_LENGTH_HIGH,   // 已接收开始命令，等待长度的高位字节
    READING_LENGTH_LOW,    // 已接收长度高位，等待长度的低位字节
    READING_DATA,          // 已接收长度，正在接收数据内容
    WAITING_FOR_END        // 已接收所有数据，等待结束命令字节
} ParserState;

// --- 全局变量和结构体定义 ---
#define ID_SIZE (ODID_ID_SIZE + 1) // 确保 ID_SIZE 包含空终止符空间

#define MAX_UAVS 8 // 定义 MAX_UAVS 数量

typedef struct id_data
{
    int flag;
    uint8_t mac[6];
    uint32_t last_seen;
    char op_id[ID_SIZE];
    char uav_id[ID_SIZE];
    double lat_d, long_d, base_lat_d, base_long_d;
    int altitude_msl, height_agl, speed, heading, rssi;
} id_data;

// 请确保这些全局变量在程序启动时正确初始化
// volatile 修饰符表明这些变量可能被程序外部或中断修改
volatile bool dump_frame_enable = false; // 在接收端，这个通常设为false，或者用于本地调试
volatile char ssid[10];
volatile struct id_data uavs[MAX_UAVS + 1]; // MAX_UAVS + 1 对应 next_uav 的实现
volatile unsigned int french_wifi = 0, odid_wifi = 0, odid_ble = 0;
volatile ODID_UAS_Data UAS_data; // OpenDroneID 结构体


// --- 辅助函数 ---

uint32_t millis()
{
    static auto start = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count());
}

/**
 * 查找或分配一个UAV结构体
 *
 * 该函数首先尝试根据MAC地址查找已存在的UAV，
 * 如果找不到，则尝试查找一个空闲的UAV槽位，
 * 如果仍然找不到，则返回最后一个UAV槽位。
 *
 * @param mac 指向6字节MAC地址的指针，用于查找匹配的UAV
 * @return 返回指向找到或分配的id_data结构体的指针
 */
struct id_data *next_uav(uint8_t *mac)
{
    int i;
    struct id_data *UAV = NULL;
    // 根据MAC地址查找已存在的UAV
    for (i = 0; i < MAX_UAVS; ++i)
    {
        if (memcmp((void *)uavs[i].mac, mac, 6) == 0)
        {
            UAV = (struct id_data *)&uavs[i];
            break; // 找到匹配的UAV后，立即跳出
        }
    }
    // 如果未找到匹配的UAV，查找第一个空闲的UAV槽位
    if (!UAV)
    {
        for (i = 0; i < MAX_UAVS; ++i)
        {
            if (!uavs[i].mac[0]) // 假设mac[0]为0表示空闲
            {
                UAV = (struct id_data *)&uavs[i];
                // 清空新分配的槽位，并设置MAC地址
                memset(UAV, 0, sizeof(struct id_data)); // 清空整个结构体
                memcpy(UAV->mac, mac, 6); // 复制MAC地址
                break;
            }
        }
    }
    // 如果仍未找到空闲槽位，使用最后一个UAV槽位 (覆盖最旧的数据)
    if (!UAV)
    {
        UAV = (struct id_data *)&uavs[MAX_UAVS - 1]; // 注意这里是 MAX_UAVS-1 而不是 MAX_UAVS (因为 uavs[MAX_UAVS] 可能是 sentinel)
        // 覆盖前清空，并设置新的MAC地址
        memset(UAV, 0, sizeof(struct id_data)); // 清空整个结构体
        memcpy(UAV->mac, mac, 6); // 复制MAC地址
    }
    return UAV;
}

/*
 *
 */

void parse_french_id(struct id_data *UAV, uint8_t *payload)
{
    int length, i, j, l, t; // index 变量未使用，已移除
    uint8_t *v;
    union {
        int32_t i32;
        uint32_t u32;
    } uav_lat, uav_long, base_lat, base_long;
    union {
        int16_t i16;
        uint16_t u16;
    } alt, height;

    uav_lat.u32 = uav_long.u32 = base_lat.u32 = base_long.u32 = 0;
    alt.u16 = height.u16 = 0;

    // 原始代码中 index 未被初始化和使用，这里根据上下文推断从 j=6 开始解析
    // payload[1] 可能是数据总长度，但 j 从 6 开始，这可能意味着 payload 有特定头部
    if (payload == NULL || payload[1] == 0) return; // 确保payload有效且长度非零
    length = payload[1];
    
    if (length <= 6) return; // 确保有足够的数据进行解析

    UAV->flag = 1;

    for (j = 6; j < length;) { // 从索引6开始解析TLV
        t = payload[j];
        l = payload[j + 1];
        v = &payload[j + 2];

        // 检查长度是否有效，防止越界
        if (j + 2 + l > length || l < 0) { // l < 0 for safety, though l is uint8_t
            // 数据包损坏或长度声明错误，跳出循环
            fprintf(stderr, "parse_french_id: Invalid TLV length detected. Breaking.\n");
            break;
        }

        switch (t) {
            case 1:
                if (v[0] != 1) {
                    return; // 特定类型1的值不符合要求，返回
                }
                break;
            case 2: // 操作员ID
                strncpy(UAV->op_id, (char *)v, (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)));
                UAV->op_id[ (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)) ] = '\0'; // 字符串终止
                break;
            case 3: // 无人机ID
                strncpy(UAV->uav_id, (char *)v, (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)));
                UAV->uav_id[ (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)) ] = '\0'; // 字符串终止
                break;
            case 4: // 无人机纬度
                if (l == 4) { // 确保长度正确
                    uav_lat.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 5: // 无人机经度
                if (l == 4) {
                    uav_long.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 6: // 海平面以上高度
                if (l == 2) {
                    alt.u16 = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
                break;
            case 7: // 地面以上高度
                if (l == 2) {
                    height.u16 = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
                break;
            case 8: // 基地纬度
                if (l == 4) {
                    base_lat.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 9: // 基地经度
                if (l == 4) {
                    base_long.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 10: // 速度
                if (l >= 1) { // 至少1字节
                    UAV->speed = v[0];
                }
                break;
            case 11: // 航向
                if (l == 2) {
                    UAV->heading = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
                break;
            default:
                // 未知类型，跳过
                break;
        }
        j += l + 2; // 移动到下一个TLV块
    }

    UAV->lat_d = 1.0e-5 * (double)uav_lat.i32;
    UAV->long_d = 1.0e-5 * (double)uav_long.i32;
    UAV->base_lat_d = 1.0e-5 * (double)base_lat.i32;
    UAV->base_long_d = 1.0e-5 * (double)base_long.i32;

    UAV->altitude_msl = alt.i16;
    UAV->height_agl = height.i16;

    return;
}

/*
 *
 */

void parse_odid(struct id_data *UAV, ODID_UAS_Data *UAS_data2)
{
    if (UAS_data2->BasicIDValid[0])
    {
        UAV->flag = 1;
        strncpy((char *)UAV->uav_id, (char *)UAS_data2->BasicID[0].UASID, ODID_ID_SIZE);
        UAV->uav_id[ODID_ID_SIZE-1] = '\0'; // 确保空终止
    }

    if (UAS_data2->OperatorIDValid)
    {
        UAV->flag = 1;
        strncpy((char *)UAV->op_id, (char *)UAS_data2->OperatorID.OperatorId, ODID_ID_SIZE);
        UAV->op_id[ODID_ID_SIZE-1] = '\0'; // 确保空终止
    }

    if (UAS_data2->LocationValid)
    {
        UAV->flag = 1;
        UAV->lat_d = UAS_data2->Location.Latitude;
        UAV->long_d = UAS_data2->Location.Longitude;
        UAV->altitude_msl = (int)UAS_data2->Location.AltitudeGeo;
        UAV->height_agl = (int)UAS_data2->Location.Height;
        UAV->speed = (int)UAS_data2->Location.SpeedHorizontal;
        UAV->heading = (int)UAS_data2->Location.Direction;
    }

    if (UAS_data2->SystemValid)
    {
        UAV->flag = 1;
        UAV->base_lat_d = UAS_data2->System.OperatorLatitude;
        UAV->base_long_d = UAS_data2->System.OperatorLongitude;
    }

    return;
}
/**
 * @brief 处理Wi-Fi混杂模式下的数据包回调函数
 *
 * 该函数用于解析接收到的Wi-Fi数据包，识别并提取无人机（UAV）广播的远程识别（Remote ID）信息。
 * 支持解析基于NAN（Neighbor Awareness Networking）、信标帧（Beacon Frame）以及特定厂商格式的数据。
 *
 * @param buffer 指向原始Wi-Fi数据包的指针
 * @param type 数据包类型（当前未使用）
 *
 * @note 该函数不返回任何值，处理结果存储在全局变量或结构体中
 */
void emu_callback(void *buffer, wifi_promiscuous_pkt_type_t type)
{
    int length, typ, len, i, j, offset;
    char ssid_tmp[10]; 
    
    uint8_t *packet_u8, *payload, *val;
    wifi_promiscuous_pkt_t *packet;
    struct id_data *UAV = NULL;
    static uint8_t mac[6], nan_dest[6] = {0x51, 0x6f, 0x9a, 0x01, 0x00, 0x00};

    // 初始化临时SSID缓存
    memset(ssid_tmp, 0, sizeof(ssid_tmp));
    
    // 将输入缓冲区转换为Wi-Fi数据包结构体
    packet = (wifi_promiscuous_pkt_t *)buffer;
    packet_u8 = (uint8_t *)buffer;
    
    // 获取数据包的有效载荷和长度
    payload = packet->payload;
    length = packet->rx_ctrl.sig_len;
    
    // 检查 payload 和 length 的有效性
    if (!payload || length <= 0) {
        fprintf(stderr, "emu_callback: Invalid payload or length received.\n");
        return;
    }

    // 查找或创建对应的UAV记录 - 使用与Arduino代码相同的MAC地址位置
    if (length < 16) {
        fprintf(stderr, "emu_callback: Payload too short to extract MAC address.\n");
        return;
    }
    UAV = next_uav(&payload[10]);
    memcpy(UAV->mac, &payload[10], 6);
    UAV->rssi = packet->rx_ctrl.rssi;
    UAV->last_seen = millis();

    // 判断是否为Beacon帧
    if (payload[0] == 0x80) // beacon 帧类型
    {
        offset = 36; // Beacon帧中信息元素(IEs)的起始偏移量
        
        // 安全地遍历Beacon帧中的信息元素
        while (offset < length)
        {
            // 检查是否有足够的字节读取typ和len
            if (offset + 2 > length) {
                break;
            }
            
            typ = payload[offset];
            len = payload[offset + 1];
            val = &payload[offset + 2];
            
            // 检查IE长度是否有效，防止越界
            if (len < 0 || offset + 2 + len > length) {
                // 如果IE长度无效，跳过这个IE并继续处理下一个
                // 使用与Arduino代码相同的处理方式：直接移动到下一个IE
                offset += len + 2;
                continue;
            }

            // 法国标准Remote ID格式 (Type DD, OUI 0x6a5c35)
            if ((typ == 0xdd) && (len >= 3) && 
                (val[0] == 0x6a) && // French OUI
                (val[1] == 0x5c) &&
                (val[2] == 0x35))
            {
                ++french_wifi;
                parse_french_id(UAV, &payload[offset]);
            }
            // Parrot或ODID标准格式 (Type DD, OUI 0x903ae6 或 0xfa0bbc)
            else if ((typ == 0xdd) && (len >= 3) &&
                     (((val[0] == 0x90) && (val[1] == 0x3a) && (val[2] == 0xe6)) || // Parrot OUI
                      ((val[0] == 0xfa) && (val[1] == 0x0b) && (val[2] == 0xbc)))) // ODID OUI
            {
                ++odid_wifi;
                j = offset + 7; // Arduino代码中使用的是 offset + 7
                if (j < length) 
                {
                    memset((void *)&UAS_data, 0, sizeof(UAS_data));
                    // 使用与Arduino代码相同的处理方式
                    odid_message_process_pack((ODID_UAS_Data *)&UAS_data, &payload[j], length - j);
                    parse_odid(UAV, (ODID_UAS_Data *)&UAS_data);
                }
            }
            // 提取SSID信息 (Type 0)
            else if ((typ == 0) && (len > 0) && (!ssid_tmp[0]))
            {
                //SSID提取逻辑
                for (i = 0; (i < 8) && (i < len); ++i)
                {
                    ssid_tmp[i] = val[i];
                }
                ssid_tmp[8] = '\0'; // 确保空终止
            }

            offset += len + 2; // 移动到下一个信息元素
        }
        
        // 如果提取到SSID，则复制到全局变量中
        if (ssid_tmp[0])
        {
            strncpy((char *)ssid, ssid_tmp, sizeof(ssid) - 1);
            ssid[sizeof(ssid) - 1] = '\0';
        }
    }

    // 如果未获取到操作ID和位置信息，则清空MAC地址
    if ((!UAV->op_id[0]) && (!UAV->lat_d))
    {
        UAV->mac[0] = 0;
    }

    return;
}

//串口操作函数

HANDLE openSerialPort(const char* portName, int baudRate) {
    HANDLE hSerial = CreateFile(portName,
                               GENERIC_READ | GENERIC_WRITE,
                               0,
                               NULL,
                               OPEN_EXISTING,
                               FILE_ATTRIBUTE_NORMAL,
                               NULL);
    
    if (hSerial == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Error opening serial port %s. GetLastError: %lu\n", portName, GetLastError());
        return NULL;
    }
    
    DCB dcb = {0};
    dcb.DCBlength = sizeof(dcb);
    
    if (!GetCommState(hSerial, &dcb)) {
        fprintf(stderr, "Error getting serial port state. GetLastError: %lu\n", GetLastError());
        CloseHandle(hSerial);
        return NULL;
    }
    
    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.StopBits = ONESTOPBIT;
    dcb.Parity = NOPARITY;
    
    if (!SetCommState(hSerial, &dcb)) {
        fprintf(stderr, "Error setting serial port state. GetLastError: %lu\n", GetLastError());
        CloseHandle(hSerial);
        return NULL;
    }
    
    COMMTIMEOUTS timeouts = {0};
    timeouts.ReadIntervalTimeout = 50; 
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.ReadTotalTimeoutMultiplier = 0; 
    
    if (!SetCommTimeouts(hSerial, &timeouts)) {
        fprintf(stderr, "Error setting serial port timeouts. GetLastError: %lu\n", GetLastError());
        CloseHandle(hSerial);
        return NULL;
    }
    
    return hSerial;
}

int readSerialData(HANDLE hSerial, uint8_t* buffer, int bufferSize) {
    DWORD bytesRead = 0;
    if (!ReadFile(hSerial, buffer, bufferSize, &bytesRead, NULL)) {
        fprintf(stderr, "Error reading from serial port. GetLastError: %lu\n", GetLastError());
        return -1; 
    }
    return bytesRead; 
}


// --- 主函数 ---

int main(int argc, char **argv)
{
    // 1. 初始化全局变量
    memset((void *)&UAS_data, 0, sizeof(ODID_UAS_Data));
    memset((void *)uavs, 0, (MAX_UAVS + 1) * sizeof(id_data)); // MAX_UAVS + 1
    memset((void *)ssid, 0, 10);
    strcpy((char *)uavs[MAX_UAVS].op_id, "NONE"); // 哨兵值？

    // 2. 打开串口
    HANDLE hSerial = openSerialPort("\\\\.\\COM3", CBR_115200);
    
    if (hSerial == NULL) {
        printf("无法打开串口 COM5\n");
        return 1;
    }
    
    printf("串口 COM3 打开成功，开始监听数据...\n");
    printf("按 ESC 键退出。\n");

    // 3. 定义串口读取和解析的状态变量
    uint8_t inputBuffer[256];                           // 从串口读取的原始字节缓冲区
    ParserState currentState = WAITING_FOR_START;       // 解析器当前状态
    
    // 用于构建完整数据帧的缓冲区
    // 假设接收到的数据帧的最大 payload 长度不会超过 MAX_FRAME_DATA_LENGTH
    uint8_t receivedDataFramePayload[MAX_FRAME_DATA_LENGTH]; 
    int dataBufferIndex = 0;                            // 当前写入 receivedDataFramePayload 的位置
    int expectedFrameDataLength = 0;                    // 预期的帧 payload 长度
    uint8_t lengthHighByte = 0;                         // 临时存储长度的高位字节

    // 4. 主循环：读取串口数据并进行解析
    while (true) {
        // 检查 ESC 键是否按下
        if (GetAsyncKeyState(VK_ESCAPE) & 0x8000) {
            printf("\n检测到 ESC 键，程序退出。\n");
            break;
        }
        
        // 从串口读取数据
        int bytesRead = readSerialData(hSerial, inputBuffer, sizeof(inputBuffer));
        
        if (bytesRead == -1) {
            fprintf(stderr, "串口读取错误，程序退出。\n");
            break;
        }
        
        if (bytesRead > 0) {
            // 逐字节处理从串口读取到的数据
            for (int i = 0; i < bytesRead; ++i) {
                uint8_t currentByte = inputBuffer[i];

                switch (currentState) {
                    case WAITING_FOR_START:
                        if (currentByte == START_COMMAND_BYTE) {
                            currentState = READING_LENGTH_HIGH;
                            dataBufferIndex = 0;           // 重置数据缓冲区索引
                            expectedFrameDataLength = 0;   // 重置预期长度
                            lengthHighByte = 0;            // 重置长度高位字节
                            // printf("[DEBUG] 检测到 START_COMMAND (0x%02X)\n", START_COMMAND_BYTE);
                        }
                        // else { printf("[DEBUG] 忽略字节 in WAITING_FOR_START: 0x%02X\n", currentByte); }
                        break;

                    case READING_LENGTH_HIGH:
                        lengthHighByte = currentByte;
                        currentState = READING_LENGTH_LOW;
                        // printf("[DEBUG] 收到长度高位字节: 0x%02X\n", lengthHighByte);
                        break;

                    case READING_LENGTH_LOW:
                        expectedFrameDataLength = (lengthHighByte << 8) | currentByte;
                        // printf("[DEBUG] 收到长度低位字节: 0x%02X. 预期总长度: %d bytes\n", currentByte, expectedFrameDataLength);

                        if (expectedFrameDataLength > MAX_FRAME_DATA_LENGTH) {
                            fprintf(stderr, "[ERROR] 预期帧长度 (%d) 超过接收缓冲区大小 (%d)。重置解析器状态。\n", expectedFrameDataLength, MAX_FRAME_DATA_LENGTH);
                            currentState = WAITING_FOR_START; // 长度异常，重置状态
                        } else if (expectedFrameDataLength == 0) {
                            // 如果数据帧 payload 长度为0，则直接进入等待结束命令的状态
                            // printf("[DEBUG] 检测到空数据帧。转入 WAITING_FOR_END。\n");
                            currentState = WAITING_FOR_END;
                        } else {
                            currentState = READING_DATA;
                        }
                        break;

                    case READING_DATA:
                        if (dataBufferIndex < expectedFrameDataLength) {
                            receivedDataFramePayload[dataBufferIndex++] = currentByte;
                        } else {
                            // 理论上不应到达这里，但作为异常处理
                            fprintf(stderr, "[ERROR] 数据缓冲区溢出 (READING_DATA)。索引 %d, 预期 %d。重置。\n", dataBufferIndex, expectedFrameDataLength);
                            currentState = WAITING_FOR_START;
                            break; 
                        }

                        if (dataBufferIndex == expectedFrameDataLength) {
                            currentState = WAITING_FOR_END;
                            // printf("[DEBUG] 已收到所有 %d 数据字节。转入 WAITING_FOR_END。\n", expectedFrameDataLength);
                        }
                        break;

                    case WAITING_FOR_END:
                        if (currentByte == END_COMMAND_BYTE) {
                            printf("\n--- 完整数据帧接收并解析完成 ---\n");
                            
                            // 5. 将接收到的 payload 封装到 wifi_promiscuous_pkt_t 结构中
                            // 并调用 emu_callback 进行处理
                            wifi_promiscuous_pkt_t received_mock_packet;
                            memset(&received_mock_packet, 0, sizeof(received_mock_packet)); // 清空结构体
                            
                            // 设置 rx_ctrl 部分
                            received_mock_packet.rx_ctrl.sig_len = expectedFrameDataLength;
                            // 这里 RSSI 和其他字段是模拟的，你可以根据需要调整。
                            // 如果发送端也发送了 RSSI，你需要在协议中定义并解析出来。
                            received_mock_packet.rx_ctrl.rssi = -50; // 模拟一个 RSSI 值

                            // 复制接收到的 payload 数据
                            if (expectedFrameDataLength > sizeof(received_mock_packet.payload)) {
                                fprintf(stderr, "[ERROR] 接收到的数据帧 PAYLOAD (%d) 超过 wifi_promiscuous_pkt_t 内部 payload 缓冲区大小。将截断。\n", expectedFrameDataLength);
                                memcpy(received_mock_packet.payload, receivedDataFramePayload, sizeof(received_mock_packet.payload));
                            } else {
                                memcpy(received_mock_packet.payload, receivedDataFramePayload, expectedFrameDataLength);
                            }
                            
                            // 调用 emu_callback 处理这个模拟的 Wi-Fi 数据包
                            emu_callback(&received_mock_packet, WIFI_PKT_MGMT); // WIFI_PKT_MGMT 是一个示例类型

                            // 6. 打印解析结果 (uavs 数组)
                            for (int k = 0; k < MAX_UAVS; ++k) // 遍历 MAX_UAVS 而不是 MAX_UAVS+1，因为 MAX_UAVS 是哨兵
                            {
                                if (uavs[k].mac[0] != 0) // 检查是否有有效的 MAC 地址 (假设 MAC 地址的第一个字节非零表示有效)
                                {
                                    std::cout << "UAV " << k + 1 << " (MAC: ";
                                    for (int j = 0; j < 6; ++j) {
                                        std::cout << std::hex << std::uppercase << (int)uavs[k].mac[j];
                                        if (j < 5) std::cout << ":";
                                    }
                                    std::cout << std::dec << "):\n";
                                    std::cout << "  操作员ID: " << uavs[k].op_id << "\n";
                                    std::cout << "  无人机ID: " << uavs[k].uav_id << "\n";
                                    std::cout << "  纬度: " << uavs[k].lat_d << "\n";
                                    std::cout << "  经度: " << uavs[k].long_d << "\n";
                                    std::cout << "  海拔 (MSL): " << uavs[k].altitude_msl << " m\n";
                                    std::cout << "  高度 (AGL): " << uavs[k].height_agl << " m\n";
                                    std::cout << "  速度: " << uavs[k].speed << " m/s\n";
                                    std::cout << "  航向: " << uavs[k].heading << " 度\n";
                                    std::cout << "  RSSI: " << uavs[k].rssi << " dBm\n";
                                    std::cout << "--------------------------\n";
                                }
                            }
                            
                            // 重置状态，准备接收下一个数据帧
                            currentState = WAITING_FOR_START;
                        } else {
                            // 预期是结束命令字节，但收到了其他字节，视为错误
                            fprintf(stderr, "[ERROR] 预期 END_COMMAND (0x%02X) 但收到 0x%02X。丢弃当前帧并重置解析器状态。\n", END_COMMAND_BYTE, currentByte);
                            currentState = WAITING_FOR_START; // 错误，重置状态
                        }
                        break;
                } // end switch (currentState)
            } // end for loop (processing inputBuffer)
        }
        
        // 不在这里添加 Sleep，因为 readSerialData 的超时已经提供了合适的等待机制。
    } // end while (true)
    
    // 7. 关闭串口
    CloseHandle(hSerial);
    printf("串口已关闭。\n");
    return 0;
}