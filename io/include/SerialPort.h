#ifndef _SERIAL_PORT_H
#define _SERIAL_PORT_H
#pragma once
#include <thread>
#include <atomic>
#include <cstdint>
#include <iostream>
#include <opencv2/opencv.hpp>
#include "Base.h"
#include <deque>
#include <mutex>
#include "logger.hpp"
#include "thread_safe_queue.hpp"
namespace io{
class SerialPort
{
public:
    SerialPort(const char *filename);
    ~SerialPort();
    bool configure_serial(int fd);
    void restart_serial(void); // 尝试重连的函数
    void read_data();
    // Clamp command angles in-place before writing so telemetry and wire
    // bytes describe the same command.
    void SendData(struct Data_Get &data);
    void Query(Data_Save &ds,const time_point &t);
    int fd;
    int last_fd;
private:
    tools::ThreadSafeQueue<Data_Save,true> queue_;         // 线程通讯队列
    std::thread serial_thread_;                       // 串口采集线程
    const char *file_name_;
    int buadrate_;
    bool DEBUG_SERIAL;
    // The read thread may reconnect while the action thread sends a frame.
    // Protect the descriptor so a reconnect cannot leave either path blocked
    // on a stale/closed descriptor.
    mutable std::mutex fd_mutex_;
    std::mutex tx_mutex_;
    bool tx_command_valid_ = false;
    uint8_t tx_last_found_ = 0;
    int32_t tx_last_yaw_ = 0;
    int32_t tx_last_pitch_ = 0;
    Data_Save data_ahead_, data_behind_;
    bool has_valid_sample_ = false;
    std::chrono::steady_clock::time_point last_receive_time_;  // 看门狗：上次收到数据的时间
    std::atomic<bool> serial_quit;                        // 串口退出标准采集

    void LimitCommandAngles(struct Data_Get &data);
};
}
/*--------------- serial data transmission ----------------*/
// static SerialPort serial_("/dev/ttyACM0");
/*--------------- serial data transmission ----------------*/
#endif
