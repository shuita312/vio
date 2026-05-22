#include "providers/oak_provider.hpp"
#include "utils/logger.hpp"
#include "utils/time_sync.hpp"
#include <cstring>
#include <fstream>   
#include <sstream>   

namespace vio {

// =================================================================
// 静态回调函数：由 Carina SDK 底层硬件中断触发
// =================================================================

static void on_imu_data(float *imu, double ts, void* userdata) {
    if (!userdata || !imu) return;
    OakProvider* provider = static_cast<OakProvider*>(userdata);
    DataBridge& bridge = provider->get_bridge();

    uint64_t dev_ts_ns = static_cast<uint64_t>(ts * 1e9);
    uint64_t current_sys_ts = vio::time::get_unix_time_ns();

    DataPacket pkt(DataType::IMU_RAW, current_sys_ts, dev_ts_ns, sizeof(ImuRawData));
    pkt.payload.resize(sizeof(ImuRawData));

    ImuRawData* raw = reinterpret_cast<ImuRawData*>(pkt.payload.data());
    raw->accel_x = imu[0];
    raw->accel_y = imu[1];
    raw->accel_z = imu[2];
    raw->gyro_x  = imu[3];
    raw->gyro_y  = imu[4];
    raw->gyro_z  = imu[5];

    bridge.push_packet(std::move(pkt));
}

static void on_camera_data(char *left, char *right, char *left1, char *right1, double ts, int w, int h, void* userdata) {
    (void)left1;   // 显式忽略未使用的双目次要流
    (void)right1;
    if (!userdata) return;
    OakProvider* provider = static_cast<OakProvider*>(userdata);
    EncodeWorker& encoder = provider->get_encoder();

    uint64_t dev_ts_ns = static_cast<uint64_t>(ts * 1e9);
    uint64_t current_sys_ts = vio::time::get_unix_time_ns();
    size_t image_size = static_cast<size_t>(w * h);

    // 极致无锁分流优势：无暗号隐写，左右目直接灌入各自专属的物理路由通道接口
    if (left) {
        encoder.push_raw_left(current_sys_ts, dev_ts_ns, reinterpret_cast<uint8_t*>(left), image_size);
    }
    if (right) {
        encoder.push_raw_right(current_sys_ts, dev_ts_ns, reinterpret_cast<uint8_t*>(right), image_size);
    }
}

// =================================================================
// 类成员函数实现
// =================================================================

// 修正构造函数初始化列表，深度绑定传入的引用类型编码器，彻底扑灭没有匹配函数的 error
OakProvider::OakProvider(EncodeWorker& encoder) 
    : encoder_(encoder)
    , width_(320)
    , height_(240)
    , fps_(30)
    , is_running_(false) {
}

OakProvider::~OakProvider() {
    stop();
}

bool OakProvider::initialize() {
    VIO_LOG_INFO("初始化 Carina A1088...");

    std::string config_path = "./oak_vio_config/custom_config.yaml";
    std::string vocab_path = "./oak_vio_config/database.bin";

    std::ifstream config_file(config_path);
    if (!config_file.is_open()) {
        VIO_LOG_ERROR("无法打开相机配置文件，请检查路径是否正确: " << config_path);
        return false;
    }
    std::stringstream buffer;
    buffer << config_file.rdbuf();
    std::string config_content = buffer.str(); 

    int ret = carina_a1088_init(
        const_cast<char*>(config_content.c_str()), 
        const_cast<char*>(vocab_path.c_str())
    );

    if (ret != 0) {
        VIO_LOG_ERROR("初始化 Carina A1088 失败，错误代码: " << ret);
        return false;
    }
    
    if (!carina_a1088_is_device_connect()) {
        VIO_LOG_ERROR("Carina A1088 设备未物理连接或未被识别！");
        return false;
    }

    // 与配置文件对齐参数
    this->width_ = 320;
    this->height_ = 240;
    this->fps_ = 30;

    // 因为在大一统管线设计中，外部编码器在 main.cpp 里已经由主控进程提前启动了，此处无需且绝不能重复点亮。

    VIO_LOG_INFO("Carina A1088 初始化成功，等待启动...");
    VIO_LOG_INFO("SN: " << carina_a1088_get_sn());
    return true;
}

void OakProvider::start() {
    if (is_running_) return;

    VIO_LOG_INFO("正在启动 Carina A1088 数据流...");

    int ret = carina_a1088_start(
        nullptr,         
        nullptr,         
        on_imu_data,     
        on_camera_data,  
        nullptr,         
        nullptr,         
        this             // 传递 this 指针桥接 C 回调环境
    );

    if (ret == 0) {
        carina_a1088_resume();
        is_running_ = true;
        VIO_LOG_INFO("Carina A1088 数据流启动成功！");
    } else {
        VIO_LOG_ERROR("启动 Carina A1088 数据流失败，错误代码: " << ret);
    }
}

void OakProvider::stop() {
    if (is_running_) {
        VIO_LOG_INFO("Stopping Carina A1088...");
        carina_a1088_pause();
        carina_a1088_stop();
        carina_a1088_release();
    
        is_running_ = false;
        VIO_LOG_INFO("Carina A1088 Stopped.");
    }
}

} // namespace vio