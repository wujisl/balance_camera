/**
 * @file image_transmit.h
 * @brief 图像回传功能接口声明
 *
 * 通过 Wi-Fi AP + TCP Server 将 RGB565 帧发送给上位机。
 * 当前 GC2145 在 SDK 中不支持 JPEG，因此回传原始 RGB565 数据。
 */

#pragma once

/**
 * @brief 初始化 Wi-Fi AP 与 TCP 图像回传服务器
 */
void setup_image_transmit(void);

/**
 * @brief 处理客户端连接并按帧率发送图像
 */
void loop_image_transmit(void);
