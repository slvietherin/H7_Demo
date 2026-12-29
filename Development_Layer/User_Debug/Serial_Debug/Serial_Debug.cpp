/**
 * @file Serial_Debug.cpp
 */

#include "Serial_Debug.h"
#include "string.h"


// 协议帧尾 (小端浮点数组协议)
const uint8_t FRAME_TAIL[4] = {0x00, 0x00, 0x80, 0x7F};

void Class_Serial_Debug::Init(UART_HandleTypeDef *huart) {
    this->huart_handle = huart;
}

void Class_Serial_Debug::Send_Raw(uint8_t *data, uint16_t len) {
    if (this->huart_handle == nullptr) return;
    // 阻塞发送，保证日志完整不乱序
    HAL_UART_Transmit_DMA(this->huart_handle, data, len);
}

// -------------------------------------------------------------------------
//  内部核心逻辑：拼接标签 + 格式化内容 + 自动换行
// -------------------------------------------------------------------------
void Class_Serial_Debug::Print_With_Label(const char *label, const char *format, va_list args) {
    // 1. 先把标签拷贝进去 (例如 "[ERROR] ")
    // snprintf 会返回写入的长度
    int offset = snprintf((char *)this->tx_buffer, DEBUG_BUFFER_SIZE, "%s", label);

    // 2. 接着标签后面，格式化用户的内容
    if (offset < DEBUG_BUFFER_SIZE) {
        int len = vsnprintf((char *)this->tx_buffer + offset, DEBUG_BUFFER_SIZE - offset, format, args);

        // 计算总长度
        int total_len = offset + len;

        // 3. 自动补回车换行 (如果用户没加)
        if (total_len > 0 && total_len < DEBUG_BUFFER_SIZE - 2) {
            if (this->tx_buffer[total_len - 1] != '\n') {
                this->tx_buffer[total_len++] = '\r';
                this->tx_buffer[total_len++] = '\n';
            }
        }

        // 4. 发送
        Send_Raw(this->tx_buffer, (uint16_t)total_len);
    }
}

// -------------------------------------------------------------------------
//  分级日志接口实现
// -------------------------------------------------------------------------

void Class_Serial_Debug::Log_Debug(const char *format, ...) {
    va_list args;
    va_start(args, format);
    Print_With_Label("[DEBUG] ", format, args);
    va_end(args);
}

void Class_Serial_Debug::Log_Info(const char *format, ...) {
    va_list args;
    va_start(args, format);
    Print_With_Label("[INFO] ", format, args);
    va_end(args);
}

void Class_Serial_Debug::Log_Warn(const char *format, ...) {
    va_list args;
    va_start(args, format);
    Print_With_Label("[WARN] ", format, args);
    va_end(args);
}

void Class_Serial_Debug::Log_Error(const char *format, ...) {
    va_list args;
    va_start(args, format);
    Print_With_Label("[ERROR] ", format, args);
    va_end(args);
}

// -------------------------------------------------------------------------
//  原有功能保持不变
// -------------------------------------------------------------------------

void Class_Serial_Debug::Printf(const char *format, ...) {
    va_list args;
    va_start(args, format);
    // Printf 不带标签，直接用空字符串
    Print_With_Label("", format, args);
    va_end(args);
}

void Class_Serial_Debug::Plot(int num, ...) {
    if (num > 10) num = 10;
    va_list args;
    va_start(args, num);
    int offset = 0;
    for (int i = 0; i < num; i++) {
        float val = (float)va_arg(args, double);
        if (offset + sizeof(float) < DEBUG_BUFFER_SIZE - 4) {
            memcpy(this->tx_buffer + offset, &val, sizeof(float));
            offset += sizeof(float);
        }
    }
    va_end(args);
    if (offset + 4 <= DEBUG_BUFFER_SIZE) {
        memcpy(this->tx_buffer + offset, FRAME_TAIL, 4);
        offset += 4;
    }
    Send_Raw(this->tx_buffer, (uint16_t)offset);
}
