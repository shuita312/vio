#include <iostream>
#include <csignal>
#include <chrono>
#include <thread>
#include <atomic>
#include <string>
#include <fstream>
#include <unistd.h> // 提供 getpid()

#include "core/data_bridge.hpp"
#include "core/encode_worker.hpp"   // ✨ 核心新增：引入三路完全解耦硬编大动脉
#include "providers/oak_provider.hpp"
#include "providers/dv89_provider.hpp"
#include "storage/storage_worker.hpp"
#include "utils/logger.hpp"
#include "utils/time_sync.hpp"

namespace vio {
    // ---------------------------------------------------------
    // 全局校时变量：单调硬件时钟与真实 UNIX 时间的纳秒级偏差值
    // 使得全局组件（如 StorageWorker）可以通过 extern 关键字无缝获取
    // ---------------------------------------------------------
    uint64_t g_unix_offset_ns = 0;
}

using namespace vio;

std::atomic<bool> g_is_running{true};
const std::string PID_FILE = "/tmp/vio_logger.pid";

// ---------------------------------------------------------
// 信号拦截：捕获 SIGINT (Ctrl+C) 和 SIGTERM (标准 Kill)
// ---------------------------------------------------------
void signal_handler(int signum) {
    VIO_LOG_WARN("Received signal " << signum << ". Initiating graceful shutdown...");
    g_is_running = false;
}

// ---------------------------------------------------------
// 辅助函数：记录当前进程 PID 到临时文件
// ---------------------------------------------------------
void write_pid_file() {
    std::ofstream pid_file(PID_FILE);
    if (pid_file.is_open()) {
        pid_file << getpid() << std::endl;
        pid_file.close();
    }
}

int main(int argc, char** argv) {
    // 1. 注册信号监听 (防强杀保护)
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    // 2. 写入 PID 文件供外部脚本调度
    write_pid_file();

    VIO_LOG_INFO("============================================");
    VIO_LOG_INFO(" VIO Data Logger Daemon Started (PID: " << getpid() << ")");
    VIO_LOG_INFO("============================================");

    // ---------------------------------------------------------
    // 3. 高精度全局时间基准校准 (Time Calibration)
    // 在系统启动、传感器尚未拉流的纯净时刻，锚定单调时钟与绝对真实时间
    // ---------------------------------------------------------
    uint64_t mono_now = vio::time::get_sys_time_ns();      // 获取均匀物理直尺（不跳变）
    uint64_t unix_now = vio::time::get_unix_time_ns();      // 获取当前的真实挂钟 UNIX 纳秒
    vio::g_unix_offset_ns = unix_now - mono_now;           // 计算绝对时间偏移量

    VIO_LOG_INFO("Executing system clock calibration...");
    VIO_LOG_INFO("  [Monotonic Raw] : " << mono_now << " ns");
    VIO_LOG_INFO("  [UNIX Wall Time]: " << unix_now << " ns");
    VIO_LOG_INFO("  [Base Offset]   : " << vio::g_unix_offset_ns << " ns (Calibrated)");

    // 4. 解析存储路径
    std::string output_dir;
    if (argc > 1) {
        output_dir = argv[1];
        if (!output_dir.empty() && output_dir.back() != '/') {
            output_dir += '/';
        }
    } else {
        // 如果没传参，默认使用秒级时间戳在 /sdcard/ 下建目录
        uint64_t unix_time = vio::time::get_unix_timestamp_sec();
        output_dir = "/sdcard/data_" + std::to_string(unix_time) + "/";
    }
    VIO_LOG_INFO("Output directory: " << output_dir);

    // ---------------------------------------------------------
    // 5. 核心组件实例化 (重构空间级对齐)
    // ---------------------------------------------------------
    DataBridge data_bridge;
    StorageWorker storage(data_bridge, output_dir);
    
    // ✨ 核心解耦重构：实例化唯一的单管线三路硬编中心，分辨率严密对齐 320x240, 30fps
    EncodeWorker shared_hardware_encoder(data_bridge, 320, 240, 30);
    
    // ✨ 核心适配传参：将硬编中心作为唯一路由，分别投喂给 OAK 双目和 DV89 采集端
    OakProvider oak(shared_hardware_encoder); 
    Dv89Provider dv89(shared_hardware_encoder, "/dev/video_dv89");

    // 6. 按照严格依赖顺序初始化 (存储优先)
    if (!storage.initialize()) {
        VIO_LOG_ERROR("Storage init failed! SD card missing or full. Exiting.");
        std::remove(PID_FILE.c_str());
        return -1;
    }
    
    // ✨ 核心适配：安全点亮唯一的全志 H.264 硬件单管线基座
    if (!shared_hardware_encoder.start()) {
        VIO_LOG_ERROR("致命错误：共享硬件编码管线拒绝点亮！VE 驱动异常。");
        std::remove(PID_FILE.c_str());
        return -1;
    }
    
    VIO_LOG_INFO("正在寻检 OAK-D 硬件流，尝试触发二次枚举...");
    bool oak_ok = false;
    if (oak.initialize()) {
        VIO_LOG_INFO(" 耀宇 Carina A1088 (OAK-D) 闭源底层管线建立成功！");
        oak_ok = true;
    } else {
        VIO_LOG_ERROR(" 耀宇双目硬件初始化失败，请检查 lib/ 下的驱动包状态或供电。");
    }

    // ✨ 核心放开：正式解除 DV89 辅助路的注释封印，同步点亮 V4L2 裸帧捕获节点
    bool dv89_ok = dv89.initialize();
    if (dv89_ok) {
        VIO_LOG_INFO(" DV89 辅助通道 V4L2 采样链路初始化圆满成功！");
    } else {
        VIO_LOG_ERROR(" DV89 辅助通道 V4L2 节点建立失败，请检查 /dev/video_dv89 映射规则。");
    }

    if (!oak_ok && !dv89_ok) {
        VIO_LOG_ERROR("Both cameras failed to initialize! Exiting.");
        shared_hardware_encoder.stop();
        std::remove(PID_FILE.c_str());
        return -1;
    }

    // 7. 启动工作线程 (先起消费者，后起生产者)
    storage.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    if (oak_ok) oak.start();
    if (dv89_ok) dv89.start(); // ✨ 放开 DV89 采集线程

    VIO_LOG_INFO("System LIVE. Waiting for termination signal...");

    // 8. Watchdog 看门狗循环
    while (g_is_running) {
        size_t q_size = data_bridge.get_approx_size();
        if (q_size > 100) {
            VIO_LOG_WARN("Watchdog: Queue size is growing large (" << q_size << "). Possible SD card IO bottleneck!");
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }

    // 9. 优雅退出序列 (非常关键，严格遵循逆序拆除原则)
    VIO_LOG_INFO("Stopping cameras...");
    if (oak_ok) oak.stop();
    if (dv89_ok) dv89.stop(); // ✨ 同步安全卸载 DV89 内核缓存映射

    VIO_LOG_INFO("Flushing pending IO Buffers to SD Card. Do NOT remove power!");
    
    // 关停硬编中枢大动脉，安全倒空所有内部 GStreamer 缓冲区
    shared_hardware_encoder.stop();
    
    // 最后停掉写卡端，固化所有的 MP4 尾封 (av_write_trailer)
    storage.stop();

    // 扫尾清理
    std::remove(PID_FILE.c_str());
    
    VIO_LOG_INFO("============================================");
    VIO_LOG_INFO(" Shutdown complete. Data saved safely. ");
    VIO_LOG_INFO("============================================");

    return 0;
}