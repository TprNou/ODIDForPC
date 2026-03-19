#include <windows.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h> // For bool type

// 定义协议中使用的开始和结束命令字节
#define START_COMMAND_BYTE 0xFE
#define END_COMMAND_BYTE   0xFF

// 定义用于存储接收数据的最大长度。
// 这必须足够大以容纳你期望的最大数据帧。
// 假设你的数据帧（不含开始/结束/长度字节）最大为2048字节。
#define MAX_FRAME_DATA_LENGTH 2048

// 定义串口解析器的状态
typedef enum {
    WAITING_FOR_START,     // 等待接收开始命令字节
    READING_LENGTH_HIGH,   // 已接收开始命令，等待长度的高位字节
    READING_LENGTH_LOW,    // 已接收长度高位，等待长度的低位字节
    READING_DATA,          // 已接收长度，正在接收数据内容
    WAITING_FOR_END        // 已接收所有数据，等待结束命令字节
} ParserState;

// --- 串口操作函数 (保持不变或微调) ---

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
    
    // 配置串口参数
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
    
    // 设置超时
    COMMTIMEOUTS timeouts = {0};
    // ReadIntervalTimeout: 两个字符之间允许的最大毫秒数。设为0表示不使用间隔超时。
    // ReadTotalTimeoutConstant: 每次读取操作的总超时常数部分。
    // ReadTotalTimeoutMultiplier: 每次读取操作的总超时乘数部分。
    // 总读取超时 = (ReadTotalTimeoutMultiplier * requested_bytes) + ReadTotalTimeoutConstant
    // 这里设置为50ms，表示ReadFile最多等待50ms来接收数据。
    timeouts.ReadIntervalTimeout = 50; 
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.ReadTotalTimeoutMultiplier = 0; // 不使用乘数部分
    
    if (!SetCommTimeouts(hSerial, &timeouts)) {
        fprintf(stderr, "Error setting serial port timeouts. GetLastError: %lu\n", GetLastError());
        CloseHandle(hSerial);
        return NULL;
    }
    
    return hSerial;
}

// 修改后的 readSerialData 函数，只读取字节，不进行字符串终止处理
int readSerialData(HANDLE hSerial, uint8_t* buffer, int bufferSize) {
    DWORD bytesRead = 0;
    // ReadFile 尝试从串口读取最多 bufferSize 字节到 buffer。
    // 它会返回实际读取的字节数，如果超时或无数据可能返回0。
    if (!ReadFile(hSerial, buffer, bufferSize, &bytesRead, NULL)) {
        // 如果 ReadFile 返回 FALSE，表示发生错误
        fprintf(stderr, "Error reading from serial port. GetLastError: %lu\n", GetLastError());
        return -1; // 表示读取失败
    }
    return bytesRead; // 返回实际读取的字节数 (可能为 0)
}

// --- 主程序逻辑 ---

int main() {
    // 打开串口COM3，波特率115200
    // 注意：在Windows上使用COM端口号大于9时，需要使用 "\\\\.\\COMX" 格式。
    HANDLE hSerial = openSerialPort("\\\\.\\COM3", CBR_115200);
    
    if (hSerial == NULL) {
        return 1; // 串口打开失败
    }
    
    printf("Serial port COM3 opened successfully. Starting data reception...\n");
    printf("Press ESC to exit.\n");
    
    // 用于从串口读取原始字节的临时缓冲区
    uint8_t inputBuffer[256]; 

    // 状态机变量
    ParserState currentState = WAITING_FOR_START;
    uint8_t receivedDataFrame[MAX_FRAME_DATA_LENGTH]; // 存储解析出来的实际数据内容
    int dataBufferIndex = 0;                          // 当前写入 receivedDataFrame 的位置
    int expectedFrameDataLength = 0;                  // 预期的帧数据长度 (不含命令字节)
    uint8_t lengthHighByte = 0;                       // 临时存储长度的高位字节

    while (true) {
        // 检查是否有ESC键按下，如果按下则退出循环
        if (GetAsyncKeyState(VK_ESCAPE) & 0x8000) {
            printf("ESC pressed. Exiting...\n");
            break;
        }
        
        // 从串口读取数据。一次最多读取 inputBuffer 的大小。
        // readSerialData 会在超时后返回实际读取的字节数（可能为0）。
        int bytesRead = readSerialData(hSerial, inputBuffer, sizeof(inputBuffer));
        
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
                            printf("[DEBUG] Detected START_COMMAND (0x%02X)\n", START_COMMAND_BYTE);
                        } else {
                            // 如果不是开始命令字节，则忽略
                            // printf("[DEBUG] Discarding byte in WAITING_FOR_START: 0x%02X\n", currentByte);
                        }
                        break;

                    case READING_LENGTH_HIGH:
                        lengthHighByte = currentByte;
                        currentState = READING_LENGTH_LOW;
                        printf("[DEBUG] Received Length High Byte: 0x%02X\n", lengthHighByte);
                        break;

                    case READING_LENGTH_LOW:
                        expectedFrameDataLength = (lengthHighByte << 8) | currentByte;
                        printf("[DEBUG] Received Length Low Byte: 0x%02X. Total expected length: %d bytes\n", currentByte, expectedFrameDataLength);

                        if (expectedFrameDataLength > MAX_FRAME_DATA_LENGTH) {
                            fprintf(stderr, "[ERROR] Expected frame length (%d) exceeds receiver buffer size (%d). Resetting parser state.\n", expectedFrameDataLength, MAX_FRAME_DATA_LENGTH);
                            currentState = WAITING_FOR_START; // 长度异常，重置状态
                        } else if (expectedFrameDataLength == 0) {
                            // 如果数据帧长度为0，则直接进入等待结束命令的状态
                            printf("[DEBUG] Empty data frame detected. Moving to WAITING_FOR_END.\n");
                            currentState = WAITING_FOR_END;
                        } else {
                            currentState = READING_DATA;
                        }
                        break;

                    case READING_DATA:
                        if (dataBufferIndex < expectedFrameDataLength) {
                            receivedDataFrame[dataBufferIndex++] = currentByte;
                        } else {
                            // 理论上如果前面的长度检查和数据接收逻辑正确，不应该到达这里
                            // 如果到达，表示逻辑错误或数据流异常，重置
                            fprintf(stderr, "[ERROR] Data buffer overflow during READING_DATA. Index %d, Expected %d. Resetting.\n", dataBufferIndex, expectedFrameDataLength);
                            currentState = WAITING_FOR_START;
                            break; // 跳出 switch，继续处理下一个字节
                        }

                        if (dataBufferIndex == expectedFrameDataLength) {
                            currentState = WAITING_FOR_END;
                            printf("[DEBUG] All %d data bytes received. Moving to WAITING_FOR_END.\n", expectedFrameDataLength);
                        }
                        break;

                    case WAITING_FOR_END:
                        if (currentByte == END_COMMAND_BYTE) {
                            printf("[DEBUG] Detected END_COMMAND (0x%02X). Frame fully received!\n", END_COMMAND_BYTE);
                            // --- 完整的数据帧已接收！ ---
                            // 此时，receivedDataFrame 存储了 expectedFrameDataLength 字节的实际数据内容。
                            // 你可以在这里调用你的解析函数来处理这些数据。

                            printf("--------------------------------------------------\n");
                            printf("Received and Parsed Frame (Length: %d bytes):\n", expectedFrameDataLength);
                            for (int k = 0; k < expectedFrameDataLength; ++k) {
                                printf("%02X ", receivedDataFrame[k]);
                                if ((k + 1) % 16 == 0) { // 每16个字节换行，方便查看
                                    printf("\n");
                                }
                            }
                            printf("\n--------------------------------------------------\n\n");

                            // 重置状态，准备接收下一个数据帧
                            currentState = WAITING_FOR_START;
                        } else {
                            // 预期是结束命令字节，但收到了其他字节，视为错误
                            fprintf(stderr, "[ERROR] Expected END_COMMAND (0x%02X) but received 0x%02X. Discarding current frame and resetting parser state.\n", END_COMMAND_BYTE, currentByte);
                            currentState = WAITING_FOR_START; // 错误，重置状态
                        }
                        break;
                } // end switch (currentState)
            } // end for loop (processing inputBuffer)
        } else if (bytesRead == -1) {
            // readSerialData 返回 -1 表示串口读取出错
            fprintf(stderr, "[ERROR] Failed to read from serial port. Exiting...\n");
            break;
        }
        
        // ReadFile 内部已经处理了超时，这里不需要额外的 Sleep。
        // 如果没有数据，它会立即返回 0 字节。
    } // end while (true)
    
    // 关闭串口
    CloseHandle(hSerial);
    printf("Serial port closed.\n");
    return 0;
}