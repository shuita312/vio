#pragma once

#include "core/data_bridge.hpp"
#include "core/encode_worker.hpp" // 深度对齐：引入全新解耦版硬编大动脉
#include <thread>
#include <atomic>
#include <string>
#include <vector>

namespace vio {

/**
 * @brief DV89 辅助摄像头数据采集与大动脉直推类
 * 彻底移除 FFmpeg 冗余组件，采用 Y 平面零拷贝方案直透给 GStreamer 单管线
 */
class Dv89Provider {
public:
    // ------------------------------------------------------------------
    // 静态配置参数 (匹配双目及全志 VE 对齐规格)
    // ------------------------------------------------------------------
    static constexpr int CAMERA_WIDTH = 320;
    static constexpr int CAMERA_HEIGHT = 240;
    static constexpr int CAMERA_FPS = 30;
    
    // ✨ 抗丢帧抗阻塞优化：将内核 V4L2 缓冲区深度从 4 扩展到 8，平滑总线抖动
    static constexpr int V4L2_BUFFER_COUNT = 8; 

    /**
     * @brief 构造函数
     * @param encoder 全局唯一的单管线三路解耦编码器引用
     */
    Dv89Provider(EncodeWorker& encoder, const std::string& device_path = "/dev/video0");
    ~Dv89Provider();

    Dv89Provider(const Dv89Provider&) = delete;
    Dv89Provider& operator=(const Dv89Provider&) = delete;

    /**
     * @brief 初始化 V4L2 节点
     */
    bool initialize();
    void start();
    void stop();

private:
    bool init_v4l2();
    void capture_loop();

private:
    EncodeWorker& encoder_; // 绑定唯一的硬编通道控制权
    std::string device_path_;
    
    std::thread capture_thread_;
    std::atomic<bool> is_running_;

    // V4L2 核心控制变量
    int v4l2_fd_;
    struct Buffer {
        void* start;
        size_t length;
    };
    std::vector<Buffer> buffers_;
};

} // namespace vio