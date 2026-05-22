#include "core/data_bridge.hpp"
#include "utils/logger.hpp"

namespace vio {

// 构造函数
DataBridge::DataBridge() {
    VIO_LOG_INFO("DataBridge (Lock-free Queue) initialized successfully.");
}

// 析构函数
DataBridge::~DataBridge() {
    size_t remain = get_approx_size();
    if (remain > 0) {
        // 如果程序异常退出时队列里还有没落盘的数据，给出警告
        VIO_LOG_WARN("DataBridge destroyed with " << remain << " unprocessed packets dropped!");
    } else {
        VIO_LOG_INFO("DataBridge destroyed cleanly.");
    }
}

// 生产者推入数据
void DataBridge::push_packet(DataPacket&& pkt) {
    // 将数据无锁推入底层队列
    packet_queue_.enqueue(std::move(pkt));
    
    // ---------------------------------------------------------
    // 容量监控防爆栈机制：
    // 如果队列积压超过 500 个包，说明消费者 (SD卡写入) 严重滞后。
    // 这在多传感器高频收发中很常见，提前抛出警告有助于排查 IO 瓶颈。
    // ---------------------------------------------------------
    size_t current_size = packet_queue_.size_approx();
    if (current_size > 500 && current_size % 100 == 0) { 
        // 使用取余是为了防止警告刷屏，每积压增加 100 报一次
        VIO_LOG_WARN("DataBridge queue is growing! Current size: " << current_size 
                     << " - Storage worker might be lagging behind!");
    }
}

// 消费者拉取数据
bool DataBridge::try_pop_packet(DataPacket& out_pkt) {
    return packet_queue_.try_dequeue(out_pkt);
}

// 获取估算大小
size_t DataBridge::get_approx_size() const {
    return packet_queue_.size_approx();
}

} // namespace vio