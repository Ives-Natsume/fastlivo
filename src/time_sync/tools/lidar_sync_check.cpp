// ============================================================================
// lidar_sync_check —— 查询 MID-360 / MID-360S 的 PPS/RMC 同步状态
//
// 背景：livox_ros_driver2 在雷达未同步时会回退到主机时钟，/livox/lidar 的
// 时间戳看起来仍然是 epoch，所以不能只靠 ROS 时间戳判断同步是否生效。
//
// 判据：
//   1) 点云包里的 time_type（最可靠，MID-360S 也支持）
//        0 = no sync, 1 = gPTP/PTP, 2 = GPS/PPS
//   2) 若固件支持，再附带打印内部 time_sync_type / last_sync_time
//      （MID-360S 对内部状态查询返回 ret_code=32，此时只依赖 time_type）
//
// 用法:   lidar_sync_check <MID360_config.json | MID360s_config.json>
// 退出码: 0 = 已同步, 1 = 未同步, 2 = 初始化/无数据
//
// 注意: 会绑定配置里的 UDP 端口；运行前请停止 livox_ros_driver2。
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

std::atomic<uint32_t> g_handle{0};
std::atomic<int> g_pcl_count{0};
std::atomic<int> g_last_time_type{-1};
std::atomic<uint64_t> g_last_timestamp{0};
std::atomic<uint32_t> g_last_dev_type{0};
std::atomic<int> g_info_count{0};
std::string g_sn;
uint16_t g_observer_id = 0;

const char* TimeTypeName(int type) {
  switch (type) {
    case 0:
      return "NO_SYNC";
    case 1:
      return "gPTP/PTP";
    case 2:
      return "GPS/PPS";
    default:
      return "UNKNOWN";
  }
}

void PointCloudObserver(uint32_t /*handle*/, const uint8_t dev_type,
                        LivoxLidarEthernetPacket* data, void*) {
  if (data == nullptr || data->data_type == kLivoxLidarImuData) return;

  const int n = g_pcl_count.fetch_add(1);
  if (n < 3) {
    uint64_t ts = 0;
    std::memcpy(&ts, data->timestamp, sizeof(ts));
    std::printf("packet %d: dev_type=%u time_type=%d (%s) timestamp=%llu points=%u\n",
                n + 1, dev_type, data->time_type,
                TimeTypeName(data->time_type),
                static_cast<unsigned long long>(ts), data->dot_num);
    std::fflush(stdout);
  }
  g_last_time_type = data->time_type;
  g_last_dev_type = dev_type;
  uint64_t ts = 0;
  std::memcpy(&ts, data->timestamp, sizeof(ts));
  g_last_timestamp = ts;
}

void InfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void*) {
  if (info == nullptr) return;
  g_handle = handle;
  g_sn = info->sn;
  std::printf("lidar online: sn=%s dev_type=%u handle=%u\n", info->sn,
              info->dev_type, handle);
  std::fflush(stdout);
}

void QueryCallback(livox_status status, uint32_t /*handle*/,
                   LivoxLidarDiagInternalInfoResponse* response, void*) {
  if (status != kLivoxLidarStatusSuccess || response == nullptr) {
    std::printf("内部状态查询失败（status=%d），改用点云 time_type\n", (int)status);
    return;
  }
  if (response->ret_code != 0) {
    // MID-360S 对 DirectLidarStateInfo 查询返回 32，属正常；点云 time_type 仍有效
    std::printf("内部状态查询 ret_code=%u（该型号可能不支持），改用点云 time_type\n",
                response->ret_code);
    return;
  }

  uint64_t local = 0, last = 0;
  int sync_type = -1;
  uint16_t offset = 0;
  for (uint16_t i = 0; i < response->param_num; ++i) {
    auto* kv = reinterpret_cast<LivoxLidarKeyValueParam*>(&response->data[offset]);
    if (kv->key == 0x8009 && kv->length >= 8) std::memcpy(&local, kv->value, 8);
    if (kv->key == 0x800A && kv->length >= 8) std::memcpy(&last, kv->value, 8);
    if (kv->key == 0x800C && kv->length >= 1) sync_type = kv->value[0];
    offset += static_cast<uint16_t>(4 + kv->length);
  }
  std::printf("内部状态: time_sync_type=%d local_time_now=%llu last_sync_time=%llu\n",
              sync_type, static_cast<unsigned long long>(local),
              static_cast<unsigned long long>(last));
  g_info_count++;
}

double HostNow() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "用法: %s <MID360_config.json|MID360s_config.json>\n",
                 argv[0]);
    return 2;
  }

  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr,
                 "错误: Livox SDK 初始化失败（检查 config 路径 / UDP 端口）\n");
    return 2;
  }
  SetLivoxLidarInfoChangeCallback(InfoChangeCallback, nullptr);
  g_observer_id = LivoxLidarAddPointCloudObserver(PointCloudObserver, nullptr);

  // 等点云包；同时尝试查询一次内部状态（不支持也没关系）。
  for (int i = 0; i < 40 && g_pcl_count.load() < 1; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (i == 4 && g_handle.load() != 0 && g_info_count.load() == 0) {
      QueryLivoxLidarInternalInfo(g_handle.load(), QueryCallback, nullptr);
    }
  }
  if (g_info_count.load() == 0 && g_handle.load() != 0) {
    QueryLivoxLidarInternalInfo(g_handle.load(), QueryCallback, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  if (g_observer_id != 0) LivoxLidarRemovePointCloudObserver(g_observer_id);
  LivoxLidarSdkUninit();

  std::printf("=== 同步状态 ===\n");
  if (!g_sn.empty()) std::printf("SN: %s\n", g_sn.c_str());
  if (g_pcl_count.load() == 0) {
    std::fprintf(stderr,
                 "错误: 没有收到点云包（雷达未上电/端口冲突/同步板未启动？）\n");
    return 2;
  }

  const int type = g_last_time_type.load();
  const uint64_t ts = g_last_timestamp.load();
  std::printf("点云包: count=%d dev_type=%u time_type=%d (%s)\n",
              g_pcl_count.load(), g_last_dev_type.load(), type,
              TimeTypeName(type));
  if (ts != 0) {
    std::printf("timestamp: %llu (%.3f s), host=%.3f, lidar-host=%+.3f s\n",
                static_cast<unsigned long long>(ts), ts / 1e9, HostNow(),
                ts / 1e9 - HostNow());
  }

  if (type == 0) {
    std::printf("结论: 未同步（time_type=0）\n");
    std::printf("  检查 LIDAR TX -> M12 pin10 (GPS IN), PPS -> pin8, GND -> pin2/3；\n");
    std::printf("  并确认同步板已执行 start（RADAR active=1）。\n");
    return 1;
  }

  std::printf("结论: 同步正常 (time_type=%d, %s)\n", type, TimeTypeName(type));
  return 0;
}
