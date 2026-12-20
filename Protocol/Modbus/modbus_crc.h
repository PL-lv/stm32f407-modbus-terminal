#ifndef MODBUS_CRC_H
#define MODBUS_CRC_H

#include <stdint.h>
// CRC 计算函数只读取原始数据，不修改原始数据。
uint16_t Modbus_CRC16(const uint8_t *data, uint16_t len); // （const）指针和内容都不可改

#endif
// 基于 STM32F407 与 Linux 的 Modbus 数据采集控制终端及 A/B 固件升级系统