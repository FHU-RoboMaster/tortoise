/**
 * @file gimbal.hpp
 * @brief 【视觉上位机代码 / 非电控固件】舵步（duo_steer）视觉上位机（sp_vision_25）串口通信头文件
 *
 * @note
 * - 本文件属于【视觉上位机端 C++ 代码】（依赖 Eigen、serial、sp_vision_25 tools），
 *   仅存放于电控仓库 `modules/vision/vision_host/` 用于协议同步与联调参考，
 *   **不加入 STM32 CMakeLists.txt，不参与电控单片机编译**。
 * - 已按舵步（舵轮步兵）需求裁剪掉原哨兵版本的底盘导航帧（NavToChassis / VisionNavFrame），
 *   仅保留与舵步电控 `modules/vision/vision_link.c` 一一对应的 `'S','P'` 双向协议帧：
 *     - 电控 -> 视觉：GimbalToVision（43 字节，USART10，115200 8N1，100 Hz）
 *     - 视觉 -> 电控：VisionToGimbal（29 字节，USART10，115200 8N1）
 */

#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{
/// 【视觉上位机代码】电控 -> 视觉姿态帧（固定 43 字节，小端 packed，帧头 'S','P'）
/// 对应舵步电控 `vision_link.c` 的 `Vision_PackTxFrame()` 与 `vision_task.c`（100 Hz 发送）。
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};  // 帧头 'S','P' (0x53, 0x50)
  uint8_t mode;                  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4];                    // 云台到世界系单位四元数，顺序 w, x, y, z（来自舵步 RS485 IMU）
  float yaw;                     // 当前云台 yaw 角（rad）
  float yaw_vel;                 // 当前云台 yaw 角速度（rad/s）
  float pitch;                   // 当前云台 pitch 角（rad，舵步实测软限位 -32° ~ +22°）
  float pitch_vel;               // 当前云台 pitch 角速度（rad/s）
  float bullet_speed;            // 当前弹速（m/s）
  uint16_t bullet_count;         // 子弹累计发射次数
  uint16_t crc16;                // CRC-16/MCRF4XX（小端，对应电控 crc_ref）
};

static_assert(sizeof(GimbalToVision) == 43, "GimbalToVision 必须是 43 字节（协议固定）");

/// 【视觉上位机代码】视觉 -> 电控控制帧（固定 29 字节，小端 packed，帧头 'S','P'）
/// 对应舵步电控 `vision_link.c` 的 `Vision_ConsumeCompleteFrame()`，
/// 舵步遥控器在“左非UP + 右DOWN”自瞄档位时接管云台与自动开火。
struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};  // 帧头 'S','P' (0x53, 0x50)
  uint8_t mode;                  // 0: 不控制, 1: 控制云台但不开火, 2: 控制云台且开火
  float yaw;                     // 目标 yaw 角（rad）
  float yaw_vel;                 // 目标 yaw 角速度前馈（rad/s）
  float yaw_acc;                 // 目标 yaw 角加速度（rad/s^2）
  float pitch;                   // 目标 pitch 角（rad）
  float pitch_vel;               // 目标 pitch 角速度前馈（rad/s）
  float pitch_acc;               // 目标 pitch 角加速度（rad/s^2）
  uint16_t crc16;                // CRC-16/MCRF4XX（小端，对应电控 crc_ref）
};

static_assert(sizeof(VisionToGimbal) == 29, "VisionToGimbal 必须是 29 字节（协议固定）");

/// 【视觉上位机代码】云台工作模式枚举（对应 GimbalToVision.mode）
enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

/// 【视觉上位机代码】从电控解码出的云台实时状态
struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};

/// 【视觉上位机代码】舵步云台串口通信管理类
class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  /// 带超时的取姿态：timeout_ms 内没有新数据就返回 false（不永久阻塞）。
  /// q() 内部是死等队列，后台线程一旦卡在里面，退出时 join 就会永远等下去。
  bool try_q(
    Eigen::Quaterniond & out, std::chrono::steady_clock::time_point t, int timeout_ms);

  /// 发送 29 字节 VisionToGimbal 云台控制帧（帧头 'S','P'）。
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  /// 发送 29 字节 VisionToGimbal 云台控制帧（结构体版本）。
  void send(io::VisionToGimbal VisionToGimbal);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  VisionToGimbal tx_data_;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  /// 返回实际读到的字节数（不保证等于 size）。
  /// 调用方必须用累积缓冲自己拼帧，不能把"读不满"当失败。
  size_t read(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
