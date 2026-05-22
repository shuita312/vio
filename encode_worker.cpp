#include "core/encode_worker.hpp"
#include "utils/logger.hpp"
#include <cstring>
#include <pthread.h> 

namespace vio {

// 全局静态芯片 VE 寄存器硬件加锁扣件，强行隔离状态机激活动作窗
static std::mutex g_hardware_ve_activation_mutex;

// ── 1. 左目硬件出口 ──
GstFlowReturn EncodeWorker::on_left_sample(GstAppSink* sink, gpointer user_data) {
    auto* self = static_cast<EncodeWorker*>(user_data);
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_OK;
    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (buffer) {
        uint64_t dev_ts = GST_BUFFER_PTS(buffer);
        constexpr uint64_t INTERVAL = 33333333ULL;
        uint64_t safe_mux_ts = self->left_frame_count_ * INTERVAL;
        self->left_frame_count_++;

        GstMapInfo map;
        if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            DataPacket out(DataType::OAK_H264_LEFT, safe_mux_ts, dev_ts, map.size);
            out.payload.assign(map.data, map.data + map.size);
            out.is_keyframe = !(GST_BUFFER_FLAGS(buffer) & GST_BUFFER_FLAG_DELTA_UNIT);
            self->get_bridge().push_packet(std::move(out));
            gst_buffer_unmap(buffer, &map);
        }
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
}

// ── 2. 右目硬件出口 ──
GstFlowReturn EncodeWorker::on_right_sample(GstAppSink* sink, gpointer user_data) {
    auto* self = static_cast<EncodeWorker*>(user_data);
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_OK;
    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (buffer) {
        uint64_t dev_ts = GST_BUFFER_PTS(buffer);
        constexpr uint64_t INTERVAL = 33333333ULL;
        uint64_t safe_mux_ts = self->right_frame_count_ * INTERVAL;
        self->right_frame_count_++;

        GstMapInfo map;
        if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            DataPacket out(DataType::OAK_H264_RIGHT, safe_mux_ts, dev_ts, map.size);
            out.payload.assign(map.data, map.data + map.size);
            out.is_keyframe = !(GST_BUFFER_FLAGS(buffer) & GST_BUFFER_FLAG_DELTA_UNIT);
            self->get_bridge().push_packet(std::move(out));
            gst_buffer_unmap(buffer, &map);
        }
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
}

// ── 3. DV89 硬件出口 ──
GstFlowReturn EncodeWorker::on_dv89_sample(GstAppSink* sink, gpointer user_data) {
    auto* self = static_cast<EncodeWorker*>(user_data);
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_OK;
    GstBuffer* buffer = gst_sample_get_buffer(sample);
    if (buffer) {
        uint64_t dev_ts = GST_BUFFER_PTS(buffer);
        constexpr uint64_t INTERVAL = 33333333ULL;
        uint64_t safe_mux_ts = self->dv89_frame_count_ * INTERVAL;
        self->dv89_frame_count_++;

        GstMapInfo map;
        if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            DataPacket out(DataType::DV89_H264, safe_mux_ts, dev_ts, map.size);
            out.payload.assign(map.data, map.data + map.size);
            out.is_keyframe = !(GST_BUFFER_FLAGS(buffer) & GST_BUFFER_FLAG_DELTA_UNIT);
            self->get_bridge().push_packet(std::move(out));
            gst_buffer_unmap(buffer, &map);
        }
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
}

EncodeWorker::EncodeWorker(DataBridge& bridge, int width, int height, int fps)
    : data_bridge_(bridge), width_(width), height_(height), fps_(fps), is_running_(false) {
}

EncodeWorker::~EncodeWorker() {
    stop();
}

bool EncodeWorker::build_single_pipeline(GstElement*& pipeline, GstElement*& appsrc, GstElement*& appsink, 
                                         const std::string& pipe_name, const std::string& src_name, 
                                         const std::string& sink_name, GstAppSinkCallbacks& cb) {
    GError* error = nullptr;
    std::string src_caps = "video/x-raw,format=GRAY8,width=" + std::to_string(width_) + 
                           ",height=" + std::to_string(height_) + ",framerate=" + std::to_string(fps_) + "/1";

    std::string desc = 
        "appsrc name=" + src_name + " is-live=true format=time block=false caps=\"" + src_caps + "\" ! " +
        "videoconvert ! omxh264videoenc output-width=" + std::to_string(width_) + 
        " output-height=" + std::to_string(height_) + " periodicity-idr=30 ! " +
        "appsink name=" + sink_name + " emit-signals=true sync=false";

    pipeline = gst_parse_launch(desc.c_str(), &error);
    if (error) {
        VIO_LOG_ERROR("管线语法故障: " << error->message);
        g_error_free(error); return false;
    }

    appsrc = gst_bin_get_by_name(GST_BIN(pipeline), src_name.c_str());
    appsink = gst_bin_get_by_name(GST_BIN(pipeline), sink_name.c_str());
    g_object_set(G_OBJECT(appsrc), "do-timestamp", FALSE, NULL);
    gst_app_sink_set_callbacks(GST_APP_SINK(appsink), &cb, this, nullptr);

    // ── ✨ 核心精髓：串行化加锁进入 PLAYING ──
    // 利用全局锁让各个管线错开 50ms 点亮，让全志驱动有充裕的时间固化上下文，杜绝 UnsupportedIndex！
    {
        std::lock_guard<std::mutex> lock(g_hardware_ve_activation_mutex);
        if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
            VIO_LOG_ERROR("全志硬件引擎拒绝为独立工位 [" << pipe_name << "] 释流。");
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
}

bool EncodeWorker::start() {
    if (is_running_) return true;
    gst_init(nullptr, nullptr);
    VIO_LOG_INFO("正在构建【多管线物理隔离、串行点亮】型三路全硬件加速大动脉...");

    left_frame_count_ = 0; right_frame_count_ = 0; dv89_frame_count_ = 0;

    GstAppSinkCallbacks cb_l = { nullptr, nullptr, on_left_sample, nullptr };
    GstAppSinkCallbacks cb_r = { nullptr, nullptr, on_right_sample, nullptr };
    GstAppSinkCallbacks cb_d = { nullptr, nullptr, on_dv89_sample, nullptr };

    if (!build_single_pipeline(pipeline_l_, appsrc_l_, appsink_l_, "Pipe_L", "src_l", "sink_l", cb_l) ||
        !build_single_pipeline(pipeline_r_, appsrc_r_, appsink_r_, "Pipe_R", "src_r", "sink_r", cb_r) ||
        !build_single_pipeline(pipeline_d_, appsrc_d_, appsink_d_, "Pipe_D", "src_d", "sink_d", cb_d)) {
        return false;
    }

    is_running_ = true;
    left_thread_  = std::thread(&EncodeWorker::left_drive_loop, this);
    right_thread_ = std::thread(&EncodeWorker::right_drive_loop, this);
    dv89_thread_  = std::thread(&EncodeWorker::dv89_drive_loop, this);

    // 专属硬件推流核心排布 (绑核保护)
    cpu_set_t cpuset_l; CPU_ZERO(&cpuset_l); CPU_SET(7, &cpuset_l); pthread_setaffinity_np(left_thread_.native_handle(), sizeof(cpu_set_t), &cpuset_l);
    cpu_set_t cpuset_r; CPU_ZERO(&cpuset_r); CPU_SET(6, &cpuset_r); pthread_setaffinity_np(right_thread_.native_handle(), sizeof(cpu_set_t), &cpuset_r);
    cpu_set_t cpuset_d; CPU_ZERO(&cpuset_d); CPU_SET(5, &cpuset_d); pthread_setaffinity_np(dv89_thread_.native_handle(), sizeof(cpu_set_t), &cpuset_d);

    VIO_LOG_INFO(">> 三管道全硬件独立对等硬编中枢拉通大胜利 <<");
    return true;
}

void EncodeWorker::stop() {
    if (!is_running_) {
        return;
    }
    is_running_ = false;
    left_cv_.notify_all(); right_cv_.notify_all(); dv89_cv_.notify_all();

    if (left_thread_.joinable())  left_thread_.join();
    if (right_thread_.joinable()) right_thread_.join();
    if (dv89_thread_.joinable())  dv89_thread_.join();

    auto clean_pipe = [](GstElement*& pipe, GstElement*& src, GstElement*& sink) {
        if (pipe) {
            gst_element_set_state(pipe, GST_STATE_NULL);
            if (src) {
                gst_object_unref(src);
            }
            if (sink) {
                gst_object_unref(sink);
            }
            gst_object_unref(pipe);
            pipe = nullptr;
            src = nullptr;
            sink = nullptr;
        }
    };
    clean_pipe(pipeline_l_, appsrc_l_, appsink_l_);
    clean_pipe(pipeline_r_, appsrc_r_, appsink_r_);
    clean_pipe(pipeline_d_, appsrc_d_, appsink_d_);

    RawImagePacket dummy;
    while (left_queue_.try_dequeue(dummy)) {}
    while (right_queue_.try_dequeue(dummy)) {}
    while (dv89_queue_.try_dequeue(dummy)) {}
    VIO_LOG_INFO("三路物理独占硬编管道安全卸载。");
}

void EncodeWorker::push_raw_left(uint64_t sys_ts, uint64_t dev_ts, const uint8_t* data, size_t size) {
    if (!is_running_) return;
    left_queue_.enqueue(RawImagePacket{ChannelType::LEFT_EYE, sys_ts, dev_ts, std::vector<uint8_t>(data, data + size)});
    left_cv_.notify_one(); 
}

void EncodeWorker::push_raw_right(uint64_t sys_ts, uint64_t dev_ts, const uint8_t* data, size_t size) {
    if (!is_running_) return;
    right_queue_.enqueue(RawImagePacket{ChannelType::RIGHT_EYE, sys_ts, dev_ts, std::vector<uint8_t>(data, data + size)});
    right_cv_.notify_one(); 
}

void EncodeWorker::push_raw_dv89(uint64_t sys_ts, uint64_t dev_ts, const uint8_t* data, size_t size) {
    if (!is_running_) return;
    dv89_queue_.enqueue(RawImagePacket{ChannelType::DV89_AUX, sys_ts, dev_ts, std::vector<uint8_t>(data, data + size)});
    dv89_cv_.notify_one(); 
}

void EncodeWorker::left_drive_loop() {
    size_t y_size = width_ * height_; size_t total = y_size * 3 / 2;
    static GstAllocator* alloc = gst_allocator_find(NULL); GstAllocationParams p; gst_allocation_params_init(&p); p.align = 63;
    while (is_running_) {
        RawImagePacket raw{};
        { std::unique_lock<std::mutex> lk(left_mtx_); left_cv_.wait(lk, [&]{ return !is_running_ || left_queue_.try_dequeue(raw); }); }
        if (!is_running_ && raw.payload.empty()) break;
        GstBuffer* buf = gst_buffer_new_allocate(alloc, total, &p);
        if (buf) {
            GstMapInfo m; if (gst_buffer_map(buf, &m, GST_MAP_WRITE)) { std::memcpy(m.data, raw.payload.data(), y_size); std::memset(m.data + y_size, 128, total - y_size); gst_buffer_unmap(buf, &m); }
            GST_BUFFER_PTS(buf) = raw.dev_ts; GST_BUFFER_DTS(buf) = raw.sys_ts;
            gst_app_src_push_buffer(GST_APP_SRC(appsrc_l_), buf);
        }
    }
}

void EncodeWorker::right_drive_loop() {
    size_t y_size = width_ * height_; size_t total = y_size * 3 / 2;
    static GstAllocator* alloc = gst_allocator_find(NULL); GstAllocationParams p; gst_allocation_params_init(&p); p.align = 63;
    while (is_running_) {
        RawImagePacket raw{};
        { std::unique_lock<std::mutex> lk(right_mtx_); right_cv_.wait(lk, [&]{ return !is_running_ || right_queue_.try_dequeue(raw); }); }
        if (!is_running_ && raw.payload.empty()) break;
        GstBuffer* buf = gst_buffer_new_allocate(alloc, total, &p);
        if (buf) {
            GstMapInfo m; if (gst_buffer_map(buf, &m, GST_MAP_WRITE)) { std::memcpy(m.data, raw.payload.data(), y_size); std::memset(m.data + y_size, 128, total - y_size); gst_buffer_unmap(buf, &m); }
            GST_BUFFER_PTS(buf) = raw.dev_ts; GST_BUFFER_DTS(buf) = raw.sys_ts;
            gst_app_src_push_buffer(GST_APP_SRC(appsrc_r_), buf);
        }
    }
}

void EncodeWorker::dv89_drive_loop() {
    size_t y_size = width_ * height_; size_t total = y_size * 3 / 2;
    static GstAllocator* alloc = gst_allocator_find(NULL); GstAllocationParams p; gst_allocation_params_init(&p); p.align = 63;
    while (is_running_) {
        RawImagePacket raw{};
        { std::unique_lock<std::mutex> lk(dv89_mtx_); dv89_cv_.wait(lk, [&]{ return !is_running_ || dv89_queue_.try_dequeue(raw); }); }
        if (!is_running_ && raw.payload.empty()) break;
        GstBuffer* buf = gst_buffer_new_allocate(alloc, total, &p);
        if (buf) {
            GstMapInfo m; if (gst_buffer_map(buf, &m, GST_MAP_WRITE)) { std::memcpy(m.data, raw.payload.data(), y_size); std::memset(m.data + y_size, 128, total - y_size); gst_buffer_unmap(buf, &m); }
            GST_BUFFER_PTS(buf) = raw.dev_ts; GST_BUFFER_DTS(buf) = raw.sys_ts;
            gst_app_src_push_buffer(GST_APP_SRC(appsrc_d_), buf);
        }
    }
}

} // namespace vio