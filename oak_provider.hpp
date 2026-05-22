#pragma once

#include "core/data_bridge.hpp"
#include "core/encode_worker.hpp" // 引入我们全新的无锁、三路解耦单管线共享编码流水线
#include "carina_a1088.h"         // 耀宇底层 SDK
#include <string>

namespace vio {

/**
 * @brief 耀宇 Carina A1088 数据采集类
 * 负责与硬件通信，将两路 RAW 裸图无锁直推外部的共享 EncodeWorker，将 IMU 数据送入 DataBridge。
 */
class OakProvider {
public:
    /**
     * @brief 构造函数
     * @param encoder 传入全局唯一的解耦型共享编码引擎
     */
    explicit OakProvider(EncodeWorker& encoder);
    ~OakProvider();

    // 禁用拷贝和赋值
    OakProvider(const OakProvider&) = delete;
    OakProvider& operator=(const OakProvider&) = delete;

    bool initialize();
    void start();
    void stop();

    // 供静态回调函数获取内部组件的接口
    DataBridge& get_bridge() { return encoder_.get_bridge(); }
    EncodeWorker& get_encoder() { return encoder_; }

private:
    // ✨ 核心重构：将内部私有独占实体升级为对外部共享实体的专属引用，完美对齐符号与传参
    EncodeWorker& encoder_;   
    
    // 基础配置缓存参数
    int width_;               
    int height_;              
    int fps_;                 
    bool is_running_;         
};

} // namespace vio