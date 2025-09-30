#include <iostream>
#include "mini_esp_wifi.h"
#include "mini_wifi.h"
#include "opendroneid.h"
#include <chrono>

#define ID_SIZE (ODID_ID_SIZE + 1)

#define MAX_UAVS 8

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

bool dump_frame_enable = false;
volatile char ssid[10];
volatile struct id_data uavs[MAX_UAVS + 1];
volatile unsigned int french_wifi = 0, odid_wifi = 0, odid_ble = 0;
volatile ODID_UAS_Data UAS_data;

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
        }
    }
    // 如果未找到匹配的UAV，查找第一个空闲的UAV槽位
    if (!UAV)
    {

        for (i = 0; i < MAX_UAVS; ++i)
        {

            if (!uavs[i].mac[0])
            {

                UAV = (struct id_data *)&uavs[i];
                break;
            }
        }
    }
    // 如果仍未找到空闲槽位，使用最后一个UAV槽位
    if (!UAV)
    {

        UAV = (struct id_data *)&uavs[MAX_UAVS - 1];
    }

    return UAV;
}

/*
 * @brief 以十六进制和ASCII格式打印数据帧内容
 *
 * 该函数将指定长度的数据帧以十六进制形式打印到串口，并在每行末尾显示对应的ASCII字符。
 * 每行显示16个字节的数据，不可打印字符显示为点号(.)。
 *
 * @param frame 指向要打印的数据帧的指针
 * @param length 数据帧的长度(字节数)
 * @return 无返回值
 */
void dump_frame(uint8_t *frame, int length)
{

    int i;
    char text[128], text2[20];

    text[0] = 0;
    text2[0] =
        text2[16] = 0;

    // 打印帧头信息，包括帧长度
    sprintf(text, "\r\nFrame, %d bytes\r\n   ", length);
    // Serial.print(text);

    // 打印列偏移量标题(0-15)
    for (i = 0; i < 16; ++i)
    {

        sprintf(text, "%02d ", i);
        // Serial.print(text);
    }

    // Serial.print("\r\n 0 ");

    // 逐字节打印帧数据，包括十六进制值和对应的ASCII字符
    for (i = 0; i < (length + 4);)
    {

        sprintf(text, "%02x ", frame[i]);
        // Serial.print(text);

        // 将可打印字符存储到text2数组中，不可打印字符用点号代替
        text2[i % 16] = ((frame[i] > 31) && (frame[i] < 127)) ? frame[i] : '.';

        // 每处理完16个字节，打印对应的ASCII字符并换行
        if ((++i % 16) == 0)
        {

            sprintf(text, "%s\r\n%2d ", text2, i / 16);
            // Serial.print(text);
        }

        text2[i % 16] = 0;
    }

    // Serial.print("\r\n\r\n");

    return;
}
/*
 *
 */

void parse_french_id(struct id_data *UAV, uint8_t *payload)
{

    int length, i, j, l, t, index;
    uint8_t *v;
    union
    {
        int32_t i32;
        uint32_t u32;
    } uav_lat, uav_long, base_lat, base_long;
    union
    {
        int16_t i16;
        uint16_t u16;
    } alt, height;

    uav_lat.u32 =
        uav_long.u32 =
            base_lat.u32 =
                base_long.u32 = 0;

    alt.u16 =
        height.u16 = 0;

    index = 0;
    length = payload[1];

    UAV->flag = 1;

    for (j = 6; j < length;)
    {

        t = payload[j];
        l = payload[j + 1];
        v = &payload[j + 2];

        switch (t)
        {

        case 1:

            if (v[0] != 1)
            {

                return;
            }

            break;

        case 2:

            for (i = 0; (i < (l - 6)) && (i < (ID_SIZE - 1)); ++i)
            {

                UAV->op_id[i] = (char)v[i + 6];
            }

            UAV->op_id[i] = 0;
            break;

        case 3:

            for (i = 0; (i < l) && (i < (ID_SIZE - 1)); ++i)
            {

                UAV->uav_id[i] = (char)v[i];
            }

            UAV->uav_id[i] = 0;
            break;

        case 4:

            for (i = 0; i < 4; ++i)
            {

                uav_lat.u32 <<= 8;
                uav_lat.u32 |= v[i];
            }

            break;

        case 5:

            for (i = 0; i < 4; ++i)
            {

                uav_long.u32 <<= 8;
                uav_long.u32 |= v[i];
            }

            break;

        case 6:

            alt.u16 = (((uint16_t)v[0]) << 8) | (uint16_t)v[1];
            break;

        case 7:

            height.u16 = (((uint16_t)v[0]) << 8) | (uint16_t)v[1];
            break;

        case 8:

            for (i = 0; i < 4; ++i)
            {

                base_lat.u32 <<= 8;
                base_lat.u32 |= v[i];
            }

            break;

        case 9:

            for (i = 0; i < 4; ++i)
            {

                base_long.u32 <<= 8;
                base_long.u32 |= v[i];
            }

            break;

        case 10:

            UAV->speed = v[0];
            break;

        case 11:

            UAV->heading = (((uint16_t)v[0]) << 8) | (uint16_t)v[1];
            break;

        default:

            break;
        }

        j += l + 2;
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
    }

    if (UAS_data2->OperatorIDValid)
    {

        UAV->flag = 1;
        strncpy((char *)UAV->op_id, (char *)UAS_data2->OperatorID.OperatorId, ODID_ID_SIZE);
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
    char ssid_tmp[10], *a;
    uint8_t *packet_u8, *payload, *val;
    wifi_promiscuous_pkt_t *packet;
    struct id_data *UAV = NULL;
    static uint8_t mac[6], nan_dest[6] = {0x51, 0x6f, 0x9a, 0x01, 0x00, 0x00};

    a = NULL;

    // 初始化临时SSID缓存
    memset(ssid_tmp, 0, 10);
    // 将输入缓冲区转换为Wi-Fi数据包结构体
    packet = (wifi_promiscuous_pkt_t *)buffer;
    packet_u8 = (uint8_t *)buffer;
    // 获取数据包的有效载荷和长度
    payload = packet->payload;
    length = packet->rx_ctrl.sig_len;
    offset = 36;

    // 查找或创建对应的UAV记录
    UAV = next_uav(&payload[10]);

    // 记录MAC地址、信号强度和最后出现时间
    memcpy(UAV->mac, &payload[10], 6);

    UAV->rssi = packet->rx_ctrl.rssi;
    UAV->last_seen = millis();

    // // 判断是否为NAN目标地址的数据包
    // if (memcmp(nan_dest, &payload[4], 6) == 0)
    // {

    //     // dump_frame(payload,length);
    //     // 解析NAN Action Frame中的ODID消息包
    //     if (odid_wifi_receive_message_pack_nan_action_frame((ODID_UAS_Data *)&UAS_data, (char *)mac, payload, length) == 0)
    //     {

    //         ++odid_wifi;

    //         parse_odid(UAV, (ODID_UAS_Data *)&UAS_data);
    //     }
    // } // 判断是否为Beacon帧
    // else
    if (payload[0] == 0x80)
    { // beacon

        offset = 36;
        // 遍历Beacon帧中的信息元素（IEs）
        while (offset < length)
        {

            typ = payload[offset];
            len = payload[offset + 1];
            val = &payload[offset + 2];
            // 法国标准Remote ID格式
            if ((typ == 0xdd) &&
                (val[0] == 0x6a) && // French
                (val[1] == 0x5c) &&
                (val[2] == 0x35))
            {

                ++french_wifi;

                parse_french_id(UAV, &payload[offset]);
            } // Parrot或ODID标准格式
            else if ((typ == 0xdd) &&
                     (((val[0] == 0x90) && (val[1] == 0x3a) && (val[2] == 0xe6)) || // Parrot
                      ((val[0] == 0xfa) && (val[1] == 0x0b) && (val[2] == 0xbc))))
            { // ODID

                ++odid_wifi;

                if ((j = offset + 7) < length)
                {

                    memset((void *)&UAS_data, 0, sizeof(UAS_data));

                    odid_message_process_pack((ODID_UAS_Data *)&UAS_data, &payload[j], length - j);

                    if (dump_frame_enable)
                        dump_frame(payload, length);
                    parse_odid(UAV, (ODID_UAS_Data *)&UAS_data);
                }
            }
            // 提取SSID信息
            else if ((typ == 0) && (!ssid_tmp[0]))
            {

                for (i = 0; (i < 8) && (i < len); ++i)
                {

                    ssid_tmp[i] = val[i];
                }
            }

            offset += len + 2;
        }
        // 如果提取到SSID，则复制到全局变量中
        if (ssid_tmp[0])
        {

            strncpy((char *)ssid, ssid_tmp, 8);
        }
        // #if 0
        //   } else if (a = (char *) memchr(payload,'G',length)) {

        //     if (memcmp(a,"GBR-OP-",7) == 0) {

        //       dump_frame(payload,length);
        //     }
        // #endif
    }

    // 如果未获取到操作ID和位置信息，则清空MAC地址
    if ((!UAV->op_id[0]) && (!UAV->lat_d))
    {

        UAV->mac[0] = 0;
    }

    return;
}

int main(int argc, char **argv)
{ //

    memset((void *)&UAS_data, 0, sizeof(ODID_UAS_Data));
    memset((void *)uavs, 0, (MAX_UAVS + 1) * sizeof(id_data));
    memset((void *)ssid, 0, 10);

    strcpy((char *)uavs[MAX_UAVS].op_id, "NONE");

    std::cout << "hello world!" << std::endl;

    return 0;
}
