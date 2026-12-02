#ifndef IO__SERIAL_PROTOCOL_HPP
#define IO__SERIAL_PROTOCOL_HPP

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
struct __attribute__((packed)) SerialToVision
{
  uint16_t head;
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  uint8_t foeColor; // 0-blue, 1-red
  float yaw;
  float pitch;
  float bullet_speed;
  float bigYaw;      // 大Yaw
  int current_robot_quantity; //当前机器人存活数量
  int blood_warn_state;  //血量值
  int game_process; //比赛进程状态（4=比赛进行时）
  float current_state_left_time;  //当前阶段剩余时间
  uint8_t is_success_ourpreempt; //我方成功站点标志（0/1）
  uint8_t is_success_enemypreempt; //敌方成功站点标志（0/1）
  float q[4];    // wxyz顺序
  uint16_t bullet_count;  // 子弹累计发送次数
  float time;
};

static_assert(sizeof(SerialToVision) <= 64);

struct __attribute__((packed)) VisionToSerial
{
  uint16_t head;
  uint8_t fire;
  uint8_t tracking;  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  uint8_t vel_control; // 0: 位置控制, 1: 速度控制
  float yaw;
  float pitch;
  float pitch_vel;
  float yaw_vel;
  float vx;
  float vy;
  float wz;
  uint8_t gyroscope;  //小陀螺
  float time;
};

static_assert(sizeof(VisionToSerial) <= 64);

enum class SerialMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct SerialState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
  float time;
};

class Serial
{
public:
  Serial(const std::string & config_path);

  ~Serial();
  float bullet_speed() const;
  SerialMode mode() const;
  SerialState state() const;

  std::string str(SerialMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool fire, bool tracking,bool vel_control, float yaw, float yaw_vel,
    float pitch, float pitch_vel, float vx, float vy, float wz, bool gyroscope,float time);

  void send(io::VisionToSerial vision_to_serial);
  void send(bool control, bool shoot, float yaw, float pitch);
private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  SerialToVision rx_data_;
  VisionToSerial tx_data_;

  SerialMode mode_ = SerialMode::IDLE;
  SerialState state_{};
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  bool read(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__SERIAL_PROTOCOL_HPP
