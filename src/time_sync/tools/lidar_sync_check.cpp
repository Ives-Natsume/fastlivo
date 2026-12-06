// ============================================================================
// lidar_sync_check —— 查询 MID-360 内部同步状态
//
// 背景：livox_ros_driver2 在雷达未同步时会回退到主机时钟，/livox/lidar 的
// 时间戳看起来仍然是 epoch，所以不能只靠 ROS 时间戳判断 PPS/RMC 是否生效。
// 这个工具直接读雷达内部的 time_sync_type / last_sync_time / local_time_now。
//
// 用法:   lidar_sync_check <MID360_config.json>
// 退出码: 0 = 已同步, 1 = 未同步, 2 = 初始化/无设备
//
// 注意: 会绑定 MID360_config.json 里 host_net_info 的 UDP 端口；运行前请
//       停止 livox_ros_driver2，否则端口冲突。
// ============================================================================

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

namespace {

struct Sample {
  bool valid = false;
  uint64_t local_time_now = 0;  // ns
  uint64_t last_sync_time = 0;  // ns
  int64_t time_offset = 0;      // ns
  int time_sync_type = -1;
  double host_time = 0.0;  // epoch seconds
};

std::atomic<uint32_t> g_handle{0};
std::atomic<int> g_count{0};
std::atomic<bool> g_failed{false};
std::string g_sn;
Sample g_samples[2];

double HostNow() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

void QueryCallback(livox_status status, uint32_t /*handle*/,
                   LivoxLidarDiagInternalInfoResponse* response, void*) {
  if (status != kLivoxLidarStatusSuccess || response == nullptr ||
      response->ret_code != 0) {
    g_failed = true;
    return;
  }

  Sample s;
  s.valid = true;
  s.host_time = HostNow();

  uint16_t offset = 0;
  for (uint16_t i = 0; i < response->param_num; ++i) {
    auto* kv =
        reinterpret_cast<LivoxLidarKeyValueParam*>(&response->data[offset]);
    switch (kv->key) {
      case 0x8009:  // local_time_now
        if (kv->length >= 8) std::memcpy(&s.local_time_now, kv->value, 8);
        break;
      case 0x800A:  // last_sync_time
        if (kv->length >= 8) std::memcpy(&s.last_sync_time, kv->value, 8);
        break;
      case 0x800B:  // time_offset
        if (kv->length >= 8) std::memcpy(&s.time_offset, kv->value, 8);
        break;
      case 0x800C:  // time_sync_type
        if (kv->length >= 1) s.time_sync_type = kv->value[0];
        break;
      default:
        break;
    }
    offset += static_cast<uint16_t>(4 + kv->length);
  }

  const int idx = g_count.load();
  if (idx < 2) {
    g_samples[idx] = s;
    g_count++;
  }
}

void InfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info,
                        void*) {
  if (info == nullptr) return;
  g_handle = handle;
  g_sn = info->sn;
  QueryLivoxLidarInternalInfo(handle, QueryCallback, nullptr);
}

const char* SyncTypeName(int type) {
  switch (type) {
    case 0:
      return "NO_SYNC";
    case 2:
      return "GPS/PPS";  // MID-360 PPS + RMC，实测值
    default:
      return "OTHER_SYNC";
  }
}

void PrintSample(const char* label, const Sample& s) {
  std::printf("%s\n", label);
  std::printf("  local_time_now : %llu  (%.3f s)\n",
              static_cast<unsigned long long>(s.local_time_now),
              s.local_time_now / 1e9);
  std::printf("  last_sync_time : %llu\n",
              static_cast<unsigned long long>(s.last_sync_time));
  std::printf("  time_offset    : %lld ns\n",
              static_cast<long long>(s.time_offset));
  std::printf("  time_sync_type : %d (%s)\n", s.time_sync_type,
              SyncTypeName(s.time_sync_type));
  std::printf("  lidar - host   : %+.3f s\n",
              s.local_time_now / 1e9 - s.host_time);
  if (s.last_sync_time != 0 && s.local_time_now >= s.last_sync_time) {
    std::printf("  last_sync_age  : %.2f s\n",
                (s.local_time_now - s.last_sync_time) / 1e9);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "用法: %s <MID360_config.json>\n", argv[0]);
    return 2;
  }

  DisableLivoxSdkConsoleLogger();
  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr,
                 "错误: Livox SDK 初始化失败（检查 config 路径 / UDP 端口）\n");
    return 2;
  }
  SetLivoxLidarInfoChangeCallback(InfoChangeCallback, nullptr);

  // 等第一帧；再隔 2s 查第二帧，确认 last_sync_time 在前进。
  for (int i = 0; i < 20 && g_count.load() < 1 && !g_failed.load(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  if (g_count.load() >= 1) {
    std::this_thread::sleep_for(std::chrono::seconds(2));
    if (g_handle.load() != 0) {
      QueryLivoxLidarInternalInfo(g_handle.load(), QueryCallback, nullptr);
    }
    for (int i = 0; i < 10 && g_count.load() < 2 && !g_failed.load(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  }
  LivoxLidarSdkUninit();

  if (g_count.load() == 0) {
    std::fprintf(stderr,
                 "错误: 没有收到雷达内部状态（雷达是否上电 / 同网段？）\n");
    return 2;
  }

  std::printf("=== MID-360 同步状态 ===\n");
  if (!g_sn.empty()) std::printf("SN: %s\n", g_sn.c_str());
  PrintSample("sample 1:", g_samples[0]);

  bool advancing = false;
  if (g_count.load() >= 2) {
    PrintSample("sample 2:", g_samples[1]);
    advancing =
        g_samples[1].last_sync_time > g_samples[0].last_sync_time;
  }

  const Sample& s = g_samples[g_count.load() - 1];
  const bool synced = (s.time_sync_type != 0) && (s.last_sync_time != 0) &&
                      (g_count.load() < 2 || advancing);
  if (synced) {
    std::printf("结论: 同步正常 (time_sync_type=%d, last_sync_time 在前进)\n",
                s.time_sync_type);
    return 0;
  }

  std::printf("结论: 未同步\n");
  std::printf(
      "  检查 LIDAR TX -> M12 pin10 (GPS IN), PPS -> pin8, GND -> pin2/3；\n");
  std::printf("  并确认同步板已执行 start（RADAR active=1）。\n");
  return 1;
}
