#pragma once

#include "data_packet.hpp"
#include "concurrentqueue.h" // 依赖 moodycamel 的无锁队列
#include <cstddef>           // 引入 size_t

namespace vio {

/**
 * @brief 数据桥接类 (DataBridge)
 * * 作用：连接数据采集线程 (OAK/DV89 Provider) 与 存储/处理线程 (Storage Worker)。
 * 特性：无锁设计、零拷贝传输、异步解耦。
 */
class DataBridge {
public:
    // 构造与析构
    DataBridge();
    ~DataBridge();

    // 禁用拷贝，防止多个桥接对象混淆导致内存或队列错乱
    DataBridge(const DataBridge&) = delete;
    DataBridge& operator=(const DataBridge&) = delete;

    /**
     * @brief 生产者调用：将采集到的数据推入缓冲区
     * @param pkt 使用 std::move 传入的数据包，调用后原 pkt 失去内存所有权
     */
    void push_packet(DataPacket&& pkt);

    /**
     * @brief 消费者调用：从缓冲区提取数据
     * @param out_pkt 用于接收弹出的数据包
     * @return true 成功获取数据；false 队列为空
     */
    bool try_pop_packet(DataPacket& out_pkt);

    /**
     * @brief 获取当前队列中的数据包估算数量
     * @return size_t 队列中排队的数据包个数
     */
    size_t get_approx_size() const;

private:
    // 底层无锁队列实例
    moodycamel::ConcurrentQueue<DataPacket> packet_queue_;
};

} // namespace vio