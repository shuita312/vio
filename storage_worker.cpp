#include "storage/storage_worker.hpp"
#include "utils/logger.hpp"
#include "utils/time_sync.hpp"
#include <filesystem>
#include <chrono>
#include <sstream>
#include <cstring>
#include <iomanip>

extern "C" {
#include <libavformat/avformat.h>
#include <libavcodec/avcodec.h>
#include <libavutil/mathematics.h>
#include <libavutil/mem.h>
}

// =====================================================================
// 1. 匿名空间 (文件内部私有辅助组件，不污染全局符号)
// =====================================================================
namespace {

static std::string get_chunk_suffix(int index) {
    std::ostringstream ss;
    ss << "_" << std::setfill('0') << std::setw(4) << index;
    return ss.str();
}

// ✨ 修正：旧版的 static 全局变量已被彻底移除，避免了与头文件中类数轴属性锁的命名与作用域冲突，完美干掉编译 Warning

} // namespace

// =====================================================================
// 2. 正式属于 vio 命名空间的具体类函数实现 
// =====================================================================
namespace vio {

StorageWorker::StorageWorker(DataBridge& bridge, const std::string& output_dir)
    : data_bridge_(bridge), output_dir_(output_dir), is_running_(false) {
    if (!output_dir_.empty() && output_dir_.back() != '/') {
        output_dir_ += '/';
    }
}

StorageWorker::~StorageWorker() {
    stop();
}

bool StorageWorker::initialize() {
    VIO_LOG_INFO("Initializing Storage Worker ...");
    try {
        buffer_imu_.resize(BUFFER_SIZE_IMU);
        buffer_sync_.resize(BUFFER_SIZE_SYNC);
    } catch (const std::bad_alloc& e) {
        VIO_LOG_ERROR("Failed to allocate IO Buffer! RAM full.");
        return false;
    }

    std::error_code ec;
    if (!std::filesystem::exists(output_dir_) && !std::filesystem::create_directories(output_dir_, ec)) {
        VIO_LOG_ERROR("Cannot create directory: " << output_dir_ << " (" << ec.message() << ")");
        return false;
    }

    return open_files();
}

bool StorageWorker::init_mp4_muxer(AVFormatContext*& ctx, AVStream*& stream, const std::string& filename, int width, int height) {
    std::string full_path = output_dir_ + filename;
    
    if (avformat_alloc_output_context2(&ctx, nullptr, "mp4", full_path.c_str()) < 0) {
        VIO_LOG_ERROR("FFmpeg: Could not allocate MP4 context for " << filename);
        return false;
    }

    stream = avformat_new_stream(ctx, nullptr);
    if (!stream) {
        VIO_LOG_ERROR("FFmpeg: Could not create video stream");
        return false;
    }

    // ── 核心参数设置 ──
    stream->codecpar->codec_id = AV_CODEC_ID_H264;
    stream->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
    stream->codecpar->width = width;
    stream->codecpar->height = height;
    stream->codecpar->format = AV_PIX_FMT_YUV420P;
    
    // 开启 Annex-B 起始码物理直通。全志图像帧内部自带的 SPS/PPS 将会在后续写入时自动充当流描述，完美秒开
    stream->codecpar->codec_tag = 0; 
    
    // 强制将分段容器内部的时轴底座换算设定为高精度纳秒刻度
    stream->time_base = {1, 1000000000}; 

    if (!(ctx->oformat->flags & AVFMT_NOFILE)) {
        if (avio_open(&ctx->pb, full_path.c_str(), AVIO_FLAG_WRITE) < 0) {
            VIO_LOG_ERROR("FFmpeg: Could not open file via avio: " << full_path);
            return false;
        }
    }

    return true;
}

bool StorageWorker::open_files() {
    std::string suffix = get_chunk_suffix(chunk_index_);

    // ✨ 状态对齐：无缝呼叫头文件中的类私有状态锁，摒弃带毒的全局匿名符号
    header_written_oak_left_  = false;
    header_written_oak_right_ = false;
    header_written_dv89_      = false;

    if (!init_mp4_muxer(fmt_ctx_oak_left_,  stream_oak_left_,  "oak_stereo_left"  + suffix + ".mp4", 320, 240)  ||
        !init_mp4_muxer(fmt_ctx_oak_right_, stream_oak_right_, "oak_stereo_right" + suffix + ".mp4", 320, 240)  ||
        !init_mp4_muxer(fmt_ctx_dv89_,      stream_dv89_,      "dv89_aux"         + suffix + ".mp4", 320, 240)) {
        return false;
    }

    file_imu_bin_.rdbuf()->pubsetbuf(buffer_imu_.data(), buffer_imu_.size());
    file_imu_bin_.open(output_dir_ + "imu_raw" + suffix + ".bin", std::ios::binary | std::ios::out | std::ios::trunc);

    file_sync_map_.rdbuf()->pubsetbuf(buffer_sync_.data(), buffer_sync_.size());
    file_sync_map_.open(output_dir_ + "sync_map" + suffix + ".log", std::ios::out | std::ios::trunc);
    file_sync_map_ << "# Sync Map Chunk " << chunk_index_ << ": format = [sys_ts_ns, dev_ts_ns, packet_type, payload_size]\n";

    if (!file_imu_bin_.is_open() || !file_sync_map_.is_open()) {
        VIO_LOG_ERROR("Failed to open binary/log logs for chunk " << chunk_index_);
        return false;
    }

    VIO_LOG_INFO(">>>> [成功] 三通道实时分段 MP4 存储组 " << chunk_index_ << " 已圆满拉通。");
    return true;
}

void StorageWorker::close_files() {
    if (fmt_ctx_oak_left_) {
        if (header_written_oak_left_) av_write_trailer(fmt_ctx_oak_left_);
        avio_closep(&fmt_ctx_oak_left_->pb);
        avformat_free_context(fmt_ctx_oak_left_);
        fmt_ctx_oak_left_ = nullptr;
    }
    if (fmt_ctx_oak_right_) {
        if (header_written_oak_right_) av_write_trailer(fmt_ctx_oak_right_);
        avio_closep(&fmt_ctx_oak_right_->pb);
        avformat_free_context(fmt_ctx_oak_right_);
        fmt_ctx_oak_right_ = nullptr;
    }
    if (fmt_ctx_dv89_) {
        if (header_written_dv89_) av_write_trailer(fmt_ctx_dv89_);
        avio_closep(&fmt_ctx_dv89_->pb);
        avformat_free_context(fmt_ctx_dv89_);
        fmt_ctx_dv89_ = nullptr;
    }
    if (file_imu_bin_.is_open())   { file_imu_bin_.flush();   file_imu_bin_.close(); }
    if (file_sync_map_.is_open())  { file_sync_map_.flush();  file_sync_map_.close(); }
}

void StorageWorker::rotate_files(uint64_t current_ts_ns) {
    close_files();
    chunk_index_++;
    current_chunk_start_ns_ = current_ts_ns;
    
    // 重置每一个独立分段视频流的相对时间起始参考轴
    chunk_start_dev_ts_left_  = 0;
    chunk_start_dev_ts_right_ = 0;
    chunk_start_dev_ts_dv89_  = 0; // ✨ 核心适配：新增 DV89 相对参考点清零
    
    open_files();
}

void StorageWorker::write_packet_to_disk(const DataPacket& pkt) {
    auto now_clock = std::chrono::system_clock::now().time_since_epoch();
    uint64_t real_unix_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now_clock).count();
    
    if (pkt.type == DataType::OAK_H264_LEFT || pkt.type == DataType::OAK_H264_RIGHT || pkt.type == DataType::DV89_H264) {
        if (pkt.payload.empty() || pkt.payload.size() <= 4) return; 

        AVFormatContext* ctx = nullptr;
        AVStream* stream = nullptr;
        bool* is_header_done = nullptr;
        uint64_t pts_ns = 0;

        // 三流解耦：前级传入的 pkt.sys_ts 已经是完美解密、完全剥离了高位暗号的纯净递增时轴
        if (pkt.type == DataType::OAK_H264_LEFT) {
            ctx = fmt_ctx_oak_left_; stream = stream_oak_left_; is_header_done = &header_written_oak_left_;
            if (chunk_start_dev_ts_left_ == 0) chunk_start_dev_ts_left_ = pkt.sys_ts;
            pts_ns = pkt.sys_ts - chunk_start_dev_ts_left_;
        } 
        else if (pkt.type == DataType::OAK_H264_RIGHT) {
            ctx = fmt_ctx_oak_right_; stream = stream_oak_right_; is_header_done = &header_written_oak_right_;
            if (chunk_start_dev_ts_right_ == 0) chunk_start_dev_ts_right_ = pkt.sys_ts;
            pts_ns = pkt.sys_ts - chunk_start_dev_ts_right_;
        } 
        else if (pkt.type == DataType::DV89_H264) {
            ctx = fmt_ctx_dv89_; stream = stream_dv89_; is_header_done = &header_written_dv89_;
            if (chunk_start_dev_ts_dv89_ == 0) chunk_start_dev_ts_dv89_ = pkt.sys_ts;
            pts_ns = pkt.sys_ts - chunk_start_dev_ts_dv89_;
        }

        if (ctx && stream && is_header_done) {
            if (!(*is_header_done)) {
                if (avformat_write_header(ctx, nullptr) >= 0) {
                    *is_header_done = true;
                    VIO_LOG_INFO("[Muxer] MP4 骨架建立并成功写头。类型标签: [" << static_cast<int>(pkt.type) << "]");
                } else {
                    VIO_LOG_ERROR("FFmpeg: Failed to write MP4 header for stream " << static_cast<int>(pkt.type));
                    return;
                }
            }

            AVPacket* av_pkt = av_packet_alloc();
            av_pkt->data = const_cast<uint8_t*>(pkt.payload.data());
            av_pkt->size = pkt.payload.size();

            // 将绝对单调的时轴步长缩放到当前容器流对应的 TimeBase
            AVRational in_time_base = {1, 1000000000};
            av_pkt->pts = av_rescale_q(pts_ns, in_time_base, stream->time_base);
            av_pkt->dts = av_pkt->pts; // 强制强等于，绝不允许出现 DTS 溢出及倒退
            av_pkt->stream_index = 0;
            
            if (pkt.is_keyframe) {
                av_pkt->flags |= AV_PKT_FLAG_KEY;
            }

            // 直接调用交错写入落盘
            av_interleaved_write_frame(ctx, av_pkt);
            av_packet_free(&av_pkt);
        }
    } 
    else if (pkt.type == DataType::IMU_RAW) {
        // IMU 原汁原味落盘，绝对不污染高精度原厂硬件 dev_ts
        file_imu_bin_.write(reinterpret_cast<const char*>(&real_unix_ns), sizeof(real_unix_ns));
        file_imu_bin_.write(reinterpret_cast<const char*>(&pkt.dev_ts), sizeof(pkt.dev_ts));
        file_imu_bin_.write(reinterpret_cast<const char*>(pkt.payload.data()), pkt.payload.size());
    }

    // 将完全解耦洗干净的时间戳安全写入同步映射表
    file_sync_map_ << real_unix_ns << "," << pkt.dev_ts << "," 
                   << pkt.sys_ts << "," << static_cast<int>(pkt.type) << "," 
                   << pkt.payload.size() << "\n";
}

void StorageWorker::process_loop() {
    DataPacket pkt;
    uint64_t worker_start_ns = vio::time::get_sys_time_ns();
    uint64_t last_rotate_ns = worker_start_ns;

    while (is_running_) {
        // 使用您底层的标准 try_pop_packet 接口实现高效非阻塞清空
        if (data_bridge_.try_pop_packet(pkt)) {
            uint64_t now_ns = vio::time::get_sys_time_ns();
            if (now_ns - last_rotate_ns >= CHUNK_DURATION_NS) {
                rotate_files(now_ns);
                last_rotate_ns = now_ns;
            }

            write_packet_to_disk(pkt);
        } else {
            // ✨ 优化：调整为 1 毫秒高爆发响应轮询，在三路硬编齐喷时瞬间排空队列
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

void StorageWorker::start() {
    if (is_running_) return;
    is_running_ = true; // ✨ 完美修复：补全了遗漏的尾部下划线，规避未定义符号报错
    worker_thread_ = std::thread(&StorageWorker::process_loop, this);
    VIO_LOG_INFO("Storage Worker thread started.");
}

void StorageWorker::stop() {
    if (is_running_) {
        is_running_ = false;
        if (worker_thread_.joinable()) worker_thread_.join();
        
        DataPacket pkt;
        size_t flushed_count = 0;
        
        // 扫尾排空处理
        while (data_bridge_.try_pop_packet(pkt)) {
            write_packet_to_disk(pkt);
            flushed_count++;
        }
        
        if (flushed_count > 0) {
            VIO_LOG_INFO("Flushed " << flushed_count << " pending packets into MP4 during shutdown.");
        }
        
        close_files();
        VIO_LOG_INFO("Storage Worker thread stopped cleanly. All MP4 and binary chunks closed gracefully.");
    }
}

} // namespace vio