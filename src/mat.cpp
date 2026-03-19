#include <iostream>
#include <windows.h> 
#include <stdio.h>   
#include <stdint.h>  
#include <stdbool.h> 
#include <string.h> 
#include <fstream>
#include <vector>
#include <mat.h>     // MATLAB��mat.hͷ�ļ�

#include "mini_esp_wifi.h"
#include "mini_wifi.h"
#include "opendroneid.h"
#include <chrono>

// --- Э�鳣����״̬������ ---
#define MAX_FRAME_DATA_LENGTH 2048

// --- ȫ�ֱ����ͽṹ�嶨�� ---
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

volatile bool dump_frame_enable = false;
volatile char ssid[10];
volatile struct id_data uavs[MAX_UAVS + 1];
volatile unsigned int french_wifi = 0, odid_wifi = 0, odid_ble = 0;
volatile ODID_UAS_Data UAS_data;

// --- �������� ---

uint32_t millis()
{
    static auto start = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count());
}

struct id_data *next_uav(uint8_t *mac)
{
    int i;
    struct id_data *UAV = NULL;
    for (i = 0; i < MAX_UAVS; ++i)
    {
        if (memcmp((void *)uavs[i].mac, mac, 6) == 0)
        {
            UAV = (struct id_data *)&uavs[i];
            break;
        }
    }
    if (!UAV)
    {
        for (i = 0; i < MAX_UAVS; ++i)
        {
            if (!uavs[i].mac[0])
            {
                UAV = (struct id_data *)&uavs[i];
                memset(UAV, 0, sizeof(struct id_data));
                memcpy(UAV->mac, mac, 6);
                break;
            }
        }
    }
    if (!UAV)
    {
        UAV = (struct id_data *)&uavs[MAX_UAVS - 1];
        memset(UAV, 0, sizeof(struct id_data));
        memcpy(UAV->mac, mac, 6);
    }
    return UAV;
}

void parse_french_id(struct id_data *UAV, uint8_t *payload)
{
    int length, j, l, t;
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

    if (payload == NULL || payload[1] == 0) return;
    length = payload[1];
    
    if (length <= 6) return;

    UAV->flag = 1;

    for (j = 6; j < length;) {
        t = payload[j];
        l = payload[j + 1];
        v = &payload[j + 2];

        if (j + 2 + l > length || l < 0) {
            fprintf(stderr, "parse_french_id: Invalid TLV length detected. Breaking.\n");
            break;
        }

        switch (t) {
            case 1:
                if (v[0] != 1) {
                    return;
                }
                break;
            case 2:
                strncpy(UAV->op_id, (char *)v, (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)));
                UAV->op_id[ (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)) ] = '\0';
                break;
            case 3:
                strncpy(UAV->uav_id, (char *)v, (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)));
                UAV->uav_id[ (l < (ID_SIZE - 1) ? l : (ID_SIZE - 1)) ] = '\0';
                break;
            case 4:
                if (l == 4) {
                    uav_lat.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 5:
                if (l == 4) {
                    uav_long.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 6:
                if (l == 2) {
                    alt.u16 = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
                break;
            case 7:
                if (l == 2) {
                    height.u16 = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
                break;
            case 8:
                if (l == 4) {
                    base_lat.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 9:
                if (l == 4) {
                    base_long.u32 = ((uint32_t)v[0] << 24) | ((uint32_t)v[1] << 16) | ((uint32_t)v[2] << 8) | (uint32_t)v[3];
                }
                break;
            case 10:
                if (l >= 1) {
                    UAV->speed = v[0];
                }
                break;
            case 11:
                if (l == 2) {
                    UAV->heading = ((uint16_t)v[0] << 8) | (uint16_t)v[1];
                }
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

void parse_odid(struct id_data *UAV, ODID_UAS_Data *UAS_data2)
{
    if (UAS_data2->BasicIDValid[0])
    {
        UAV->flag = 1;
        strncpy((char *)UAV->uav_id, (char *)UAS_data2->BasicID[0].UASID, ODID_ID_SIZE);
        UAV->uav_id[ODID_ID_SIZE-1] = '\0';
    }

    if (UAS_data2->OperatorIDValid)
    {
        UAV->flag = 1;
        strncpy((char *)UAV->op_id, (char *)UAS_data2->OperatorID.OperatorId, ODID_ID_SIZE);
        UAV->op_id[ODID_ID_SIZE-1] = '\0';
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

void emu_callback(void *buffer, wifi_promiscuous_pkt_type_t type)
{
    int length, typ, len, i, j, offset;
    char ssid_tmp[10]; 
    
    uint8_t *packet_u8, *payload;
    wifi_promiscuous_pkt_t *packet;
    struct id_data *UAV = NULL;
    static uint8_t nan_dest[6] = {0x51, 0x6f, 0x9a, 0x01, 0x00, 0x00};

    memset(ssid_tmp, 0, sizeof(ssid_tmp));
    
    packet = (wifi_promiscuous_pkt_t *)buffer;
    packet_u8 = (uint8_t *)buffer;
    
    payload = packet->payload;
    length = packet->rx_ctrl.sig_len;
    
    if (!payload || length <= 0) {
        fprintf(stderr, "emu_callback: Invalid payload or length received.\n");
        return;
    }

    if (length < 16) {
        fprintf(stderr, "emu_callback: Payload too short to extract MAC address.\n");
        return;
    }
    UAV = next_uav(&payload[10]);
    memcpy(UAV->mac, &payload[10], 6);
    UAV->rssi = packet->rx_ctrl.rssi;
    UAV->last_seen = millis();

    if (payload[0] == 0x80)
    {
        offset = 36;
        
        while (offset < length)
        {
            if (offset + 2 > length) {
                break;
            }
            
            typ = payload[offset];
            len = payload[offset + 1];
            uint8_t *val = &payload[offset + 2];
            
            if (len < 0 || offset + 2 + len > length) {
                offset += len + 2;
                continue;
            }

            if ((typ == 0xdd) && (len >= 3) && 
                (val[0] == 0x6a) &&
                (val[1] == 0x5c) &&
                (val[2] == 0x35))
            {
                ++french_wifi;
                parse_french_id(UAV, &payload[offset]);
            }
            else if ((typ == 0xdd) && (len >= 3) &&
                     (((val[0] == 0x90) && (val[1] == 0x3a) && (val[2] == 0xe6)) ||
                      ((val[0] == 0xfa) && (val[1] == 0x0b) && (val[2] == 0xbc))))
            {
                ++odid_wifi;
                j = offset + 7;
                if (j < length) 
                {
                    memset((void *)&UAS_data, 0, sizeof(UAS_data));
                    odid_message_process_pack((ODID_UAS_Data *)&UAS_data, &payload[j], length - j);
                    parse_odid(UAV, (ODID_UAS_Data *)&UAS_data);
                }
            }
            else if ((typ == 0) && (len > 0) && (!ssid_tmp[0]))
            {
                for (i = 0; (i < 8) && (i < len); ++i)
                {
                    ssid_tmp[i] = val[i];
                }
                ssid_tmp[8] = '\0';
            }

            offset += len + 2;
        }
        
        if (ssid_tmp[0])
        {
            strncpy((char *)ssid, ssid_tmp, sizeof(ssid) - 1);
            ssid[sizeof(ssid) - 1] = '\0';
        }
    }

    if ((!UAV->op_id[0]) && (!UAV->lat_d))
    {
        UAV->mac[0] = 0;
    }

    return;
}

// ʹ��MATLAB��mat.h���ȡ.mat�ļ�
bool readMatFileWithMatH(const char* filename, std::vector<uint8_t>& data) {
    MATFile *pmat = NULL;
    mxArray *pa = NULL;
    
    std::cout << "ʹ��MATLAB mat.h����ļ�: " << filename << std::endl;
    
    // ��MAT�ļ�
    pmat = matOpen(filename, "r");
    if (pmat == NULL) {
        std::cerr << "����: �޷���MAT�ļ� " << filename << std::endl;
        return false;
    }
    
    // ��ȡMAT�ļ��еı����б�
    int numVars;
    char **varNames = matGetDir(pmat, &numVars);
    
    if (varNames == NULL) {
        std::cerr << "����: �޷���ȡMAT�ļ�Ŀ¼" << std::endl;
        matClose(pmat);
        return false;
    }
    
    std::cout << "MAT�ļ����ҵ� " << numVars << " ������" << std::endl;
    
    // �������б���
    for (int i = 0; i < numVars; i++) {
        std::cout << "��ȡ����: " << varNames[i] << std::endl;
        
        // ��ȡ����
        pa = matGetVariable(pmat, varNames[i]);
        if (pa == NULL) {
            std::cerr << "����: �޷���ȡ���� " << varNames[i] << std::endl;
            continue;
        }
        
        // ��ȡ������Ϣ
        size_t numDims = mxGetNumberOfDimensions(pa);
        const size_t *dims = mxGetDimensions(pa);
        size_t totalElements = mxGetNumberOfElements(pa);
        mxClassID classID = mxGetClassID(pa);
        
        std::cout << "  ����: " << classID << ", ά��: " << numDims << ", ��Ԫ����: " << totalElements << std::endl;
        if (numDims > 0) {
            std::cout << "  ά�ȴ�С: [";
            for (size_t j = 0; j < numDims; j++) {
                std::cout << dims[j];
                if (j < numDims - 1) std::cout << " x ";
            }
            std::cout << "]" << std::endl;
        }
        
        // ������ͬ���͵�����
        bool dataExtracted = false;
        
        switch (classID) {
            case mxDOUBLE_CLASS: {
                std::cout << "  ����double��������..." << std::endl;
                double *doubleData = (double *)mxGetData(pa);
                data.resize(totalElements);
                
                for (size_t j = 0; j < totalElements; j++) {
                    double value = doubleData[j];
                    // ��doubleת��Ϊuint8_t��ע�ⷶΧ���
                    if (value < 0) value = 0;
                    if (value > 255) value = 255;
                    data[j] = (uint8_t)value;
                }
                dataExtracted = true;
                std::cout << "  �ɹ�ת�� " << totalElements << " ��doubleԪ�ص�uint8_t" << std::endl;
                break;
            }
                
            case mxUINT8_CLASS: {
                std::cout << "  ����uint8��������..." << std::endl;
                uint8_t *uint8Data = (uint8_t *)mxGetData(pa);
                data.assign(uint8Data, uint8Data + totalElements);
                dataExtracted = true;
                std::cout << "  �ɹ���ȡ " << totalElements << " ��uint8Ԫ��" << std::endl;
                break;
            }
                
            case mxINT8_CLASS: {
                std::cout << "  ����int8��������..." << std::endl;
                int8_t *int8Data = (int8_t *)mxGetData(pa);
                data.resize(totalElements);
                
                for (size_t j = 0; j < totalElements; j++) {
                    // ���з���ת��Ϊ�޷���
                    data[j] = (uint8_t)(int8Data[j] & 0xFF);
                }
                dataExtracted = true;
                std::cout << "  �ɹ�ת�� " << totalElements << " ��int8Ԫ�ص�uint8_t" << std::endl;
                break;
            }
                
            case mxSINGLE_CLASS: {
                std::cout << "  ����single��������..." << std::endl;
                float *floatData = (float *)mxGetData(pa);
                data.resize(totalElements);
                
                for (size_t j = 0; j < totalElements; j++) {
                    float value = floatData[j];
                    // ��floatת��Ϊuint8_t��ע�ⷶΧ���
                    if (value < 0) value = 0;
                    if (value > 255) value = 255;
                    data[j] = (uint8_t)value;
                }
                dataExtracted = true;
                std::cout << "  �ɹ�ת�� " << totalElements << " ��singleԪ�ص�uint8_t" << std::endl;
                break;
            }
                
            default:
                std::cout << "  ��֧�ֵ���������: " << classID << "������" << std::endl;
                break;
        }
        
        // ������ǰ����
        mxDestroyArray(pa);
        pa = NULL;
        
        // ����ɹ���ȡ���ݣ��˳�ѭ��
        if (dataExtracted) {
            break;
        }
    }
    
    // �����������б�
    mxFree(varNames);
    
    // �ر�MAT�ļ�
    matClose(pmat);
    
    if (data.empty()) {
        std::cerr << "����: δ����MAT�ļ����ҵ����õ�����" << std::endl;
        return false;
    }
    
    std::cout << "�ɹ���MAT�ļ���ȡ " << data.size() << " �ֽ�����" << std::endl;
    return true;
}

// ����Wi-Fi֡����ʼλ��
size_t findWiFiFramesStart(const std::vector<uint8_t>& data) {
    // Ѱ�ҵ��͵�Wi-Fi֡����
    for (size_t i = 0; i < data.size() - 2; i++) {
        // Ѱ��Beacon֡���� (0x80) ������֡����
        if (data[i] == 0x80 || data[i] == 0x08 || data[i] == 0x88) {
            std::cout << "��ƫ�� " << i << " ���ҵ����ܵ�Wi-Fi֡ (����: 0x" 
                      << std::hex << (int)data[i] << std::dec << ")" << std::endl;
            return i;
        }
    }
    std::cout << "δ�ҵ���ȷ��Wi-Fi֡��ʼ�����ӿ�ͷ����" << std::endl;
    return 0;
}

// ����Wi-Fi֡����
void processWiFiFrames(const std::vector<uint8_t>& frameData) {
    int framesProcessed = 0;
    size_t pos = 0;
    
    std::cout << "\n��ʼ����Wi-Fi֡����..." << std::endl;
    std::cout << "�����ܴ�С: " << frameData.size() << " �ֽ�" << std::endl;
    
    while (pos < frameData.size()) {
        // ���ʣ�������Ƿ��㹻����һ������Wi-Fi֡
        if (pos + 36 > frameData.size()) {
            break; // ʣ�����ݲ����Թ���һ��������Beacon֡
        }
        
        // ���֡����
        uint8_t frameControl = frameData[pos];
        uint8_t frameType = frameControl & 0x0F; // ֡�����ڵ�4λ
        uint8_t frameSubtype = (frameControl >> 4) & 0x0F; // ֡�������ڸ�4λ
        
        // ��������֡������0�������е�Beacon֡��������8��
        if (frameType == 0x00 && frameSubtype == 0x08) { // Beacon֡
            // ����֡���� - ����һ���򻯷���
            // ��ʵ��Ӧ���У�Ӧ�ý���֡�������ṹ
            size_t frameLength = 60; // ��СBeacon֡����
            
            // ���Դ�֡�л�ȡʵ�ʳ���
            if (pos + 2 < frameData.size()) {
                // Wi-Fi֡�ĵ�2-3�ֽ���duration�ֶΣ����ǳ���
                // ������Ҫͨ��������ϢԪ������ȡʵ�ʳ���
                // ����ʹ�ü򻯵Ĺ̶����ȹ���
                frameLength = 60 + (rand() % 100); // �������������ʾ
                
                if (pos + frameLength > frameData.size()) {
                    frameLength = frameData.size() - pos;
                }
            }
            
            framesProcessed++;
            printf("\n--- ����Wi-Fi֡ #%d (����: Beacon, ƫ��: %zu, ����: %zu) ---\n", 
                   framesProcessed, pos, frameLength);
            
            // ��ӡ֡��ǰ�����ֽ����ڵ���
            std::cout << "֡ǰ16�ֽ�: ";
            for (int i = 0; i < 16 && (pos + i) < frameData.size(); i++) {
                printf("%02X ", frameData[pos + i]);
            }
            std::cout << std::endl;
            
            // ����ģ���Wi-Fi���ݰ��ṹ
            wifi_promiscuous_pkt_t received_mock_packet;
            memset(&received_mock_packet, 0, sizeof(received_mock_packet));
            
            // ���ý��տ�����Ϣ
            received_mock_packet.rx_ctrl.sig_len = frameLength;
            received_mock_packet.rx_ctrl.rssi = -60; // ģ��RSSIֵ
            
            // ����֡���ݵ�payload
            size_t copyLength = (frameLength < sizeof(received_mock_packet.payload)) ? 
                               frameLength : sizeof(received_mock_packet.payload);
            memcpy(received_mock_packet.payload, &frameData[pos], copyLength);
            
            // ���ûص������������֡
            emu_callback(&received_mock_packet, WIFI_PKT_MGMT);
            
            // �ƶ�����һ��֡���򻯴�����ʵ��Ӧ�ø���֡�����ֶΣ�
            pos += frameLength;
        } else {
            // �������Beacon֡�����������ֽڼ�������
            pos++;
        }
        
        // ��ֹ����ѭ��
        if (framesProcessed > 100) {
            std::cout << "�Ѵﵽ���֡������������" << std::endl;
            break;
        }
    }
    
    std::cout << "�ܹ������� " << framesProcessed << " ��Wi-Fi֡" << std::endl;
}

// --- ������ ---

int main(int argc, char **argv)
{
    // 1. ��ʼ��ȫ�ֱ���
    memset((void *)&UAS_data, 0, sizeof(ODID_UAS_Data));
    memset((void *)uavs, 0, (MAX_UAVS + 1) * sizeof(id_data));
    memset((void *)ssid, 0, 10);
    strcpy((char *)uavs[MAX_UAVS].op_id, "NONE");

    // 2. ʹ��MATLAB mat.h���ȡ.mat�ļ�
    std::vector<uint8_t> fileData;
    const char* matFilename = "psdu1.mat"; // �޸�Ϊ���.mat�ļ�·��
    
    if (!readMatFileWithMatH(matFilename, fileData)) {
        std::cerr << "�޷���ȡ.mat�ļ��������˳���" << std::endl;
        return -1;
    }

    // 3. ����Wi-Fi֡����ʼλ��
    size_t frameStart = findWiFiFramesStart(fileData);
    std::vector<uint8_t> frameData;
    
    if (frameStart > 0) {
        std::cout << "��ƫ�� " << frameStart << " ��ʼ��ȡWi-Fi֡����" << std::endl;
        frameData.assign(fileData.begin() + frameStart, fileData.end());
    } else {
        frameData = fileData;
    }

    // 4. ����Wi-Fi֡����
    processWiFiFrames(frameData);

    // 5. ��ӡ�������
    std::cout << "\n=== ����������� ===" << std::endl;
    
    int uavCount = 0;
    for (int k = 0; k < MAX_UAVS; ++k) {
        if (uavs[k].mac[0] != 0) {
            uavCount++;
        }
    }
    std::cout << "��⵽��UAV����: " << uavCount << std::endl;
    
    if (uavCount > 0) {
        for (int k = 0; k < MAX_UAVS; ++k) {
            if (uavs[k].mac[0] != 0) {
                std::cout << "\nUAV " << k + 1 << " (MAC: ";
                for (int j = 0; j < 6; ++j) {
                    printf("%02X", uavs[k].mac[j]);
                    if (j < 5) std::cout << ":";
                }
                std::cout << "):\n";
                std::cout << "  ����ԱID: " << (uavs[k].op_id[0] ? uavs[k].op_id : "N/A") << "\n";
                std::cout << "  ���˻�ID: " << (uavs[k].uav_id[0] ? uavs[k].uav_id : "N/A") << "\n";
                std::cout << "  γ��: " << uavs[k].lat_d << "\n";
                std::cout << "  ����: " << uavs[k].long_d << "\n";
                std::cout << "  ���� (MSL): " << uavs[k].altitude_msl << " m\n";
                std::cout << "  �߶� (AGL): " << uavs[k].height_agl << " m\n";
                std::cout << "  �ٶ�: " << uavs[k].speed << " m/s\n";
                std::cout << "  ����: " << uavs[k].heading << " ��\n";
                std::cout << "  RSSI: " << uavs[k].rssi << " dBm\n";
                std::cout << "--------------------------\n";
            }
        }
    } else {
        std::cout << "δ��⵽�κ�UAV����" << std::endl;
    }

    std::cout << "\n���ݽ�����ɡ�" << std::endl;
    return 0;
}