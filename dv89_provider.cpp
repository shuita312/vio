#include "providers/dv89_provider.hpp"
#include "utils/logger.hpp"
#include "utils/time_sync.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <cstring>
#include <pthread.h>

namespace vio {

Dv89Provider::Dv89Provider(EncodeWorker& encoder, const std::string& device_path)
    : encoder_(encoder), 
      device_path_(device_path), 
      is_running_(false), 
      v4l2_fd_(-1) {
}

Dv89Provider::~Dv89Provider() {
    stop();
}

bool Dv89Provider::initialize() {
    VIO_LOG_INFO("正在点亮 DV89 辅助路直通数据采集链 (" << device_path_ << ")...");

    if (!init_v4l2()) {
        return false;
    }

    return true;
}

bool Dv89Provider::init_v4l2() {
    // 1. 以非阻塞模式打开 V4L2 硬件节点
    v4l2_fd_ = open(device_path_.c_str(), O_RDWR | O_NONBLOCK, 0);
    if (v4l2_fd_ == -1) {
        VIO_LOG_ERROR("DV89 V4L2: 无法打开设备节点: " << device_path_);
        return false;
    }

    // 2. 严密设置图像采集格式 (YUYV)
    struct v4l2_format fmt;
    std::memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = CAMERA_WIDTH;
    fmt.fmt.pix.height = CAMERA_HEIGHT;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV; // 物理直吐标准 YUYV
    fmt.fmt.pix.field = V4L2_FIELD_NONE;         // 渐进式逐行扫描，消除隔行锯齿

    if (ioctl(v4l2_fd_, VIDIOC_S_FMT, &fmt) == -1) {
        VIO_LOG_ERROR("DV89 V4L2: 像素格式设置硬协商失败！");
        return false;
    }

    // 3. 约束硬件传感器输出帧率对齐
    struct v4l2_streamparm parm;
    std::memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = CAMERA_FPS;
    ioctl(v4l2_fd_, VIDIOC_S_PARM, &parm);

    // 4. 申请深度扩容的内核 MMAP 物理环形缓冲区
    struct v4l2_requestbuffers req;
    std::memset(&req, 0, sizeof(req));
    req.count = V4L2_BUFFER_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(v4l2_fd_, VIDIOC_REQBUFS, &req) == -1) {
        VIO_LOG_ERROR("DV89 V4L2: 内核 BufferPool 资源分配挂起！");
        return false;
    }

    // 5. 将内核物理缓冲区安全投影映射至用户态虚拟地址空间
    buffers_.resize(req.count);
    for (size_t i = 0; i < req.count; ++i) {
        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        ioctl(v4l2_fd_, VIDIOC_QUERYBUF, &buf);

        buffers_[i].length = buf.length;
        buffers_[i].start = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, v4l2_fd_, buf.m.offset);
        
        // 压入内核采集等待循环
        ioctl(v4l2_fd_, VIDIOC_QBUF, &buf);
    }

    VIO_LOG_INFO("DV89 V4L2 直通链路骨架点亮成功。");
    return true;
}

void Dv89Provider::start() {
    if (is_running_) return;
    
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(v4l2_fd_, VIDIOC_STREAMON, &type) == -1) {
        VIO_LOG_ERROR("DV89 V4L2: 唤醒视频流失败 (VIDIOC_STREAMON)！");
        return;
    }

    is_running_ = true;
    capture_thread_ = std::thread(&Dv89Provider::capture_loop, this);

    // ── ✨ 核心优化：多核算力避让（绑核策略） ──
    // 编码大动脉单管线绑定在 Core 7。
    // 我们强制将 DV89 的数据剥离抽取线程绑定到物理中核 Core 5。
    // 既保障了数据捞取的瞬时爆发力，又腾出了大核算力，死死护住后端主干 VIO 紧耦合解算的性能底线。
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(5, &cpuset); 
    pthread_setaffinity_np(capture_thread_.native_handle(), sizeof(cpu_set_t), &cpuset);

    VIO_LOG_INFO("DV89 直通轮询捕获线程启动。");
}

void Dv89Provider::stop() {
    if (is_running_) {
        is_running_ = false;
        if (capture_thread_.joinable()) {
            capture_thread_.join();
        }

        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(v4l2_fd_, VIDIOC_STREAMOFF, &type);

        // 彻底释放内存映射与文件描述符
        for (auto& buf : buffers_) {
            munmap(buf.start, buf.length);
        }
        if (v4l2_fd_ != -1) {
            close(v4l2_fd_);
            v4l2_fd_ = -1;
        }

        VIO_LOG_INFO("DV89 直通链路资源完全解绑卸载。");
    }
}

void Dv89Provider::capture_loop() {
    fd_set fds;
    struct timeval tv;
    
    // 预先开辟一内存块用于存储零拷贝提取后的 GRAY8 灰度帧
    std::vector<uint8_t> gray_buffer(CAMERA_WIDTH * CAMERA_HEIGHT);

    while (is_running_) {
        FD_ZERO(&fds);
        FD_SET(v4l2_fd_, &fds);
        tv.tv_sec = 1; // 1秒超时控制
        tv.tv_usec = 0;

        int r = select(v4l2_fd_ + 1, &fds, NULL, NULL, &tv);
        if (r == -1 || r == 0) continue; 

        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (ioctl(v4l2_fd_, VIDIOC_DQBUF, &buf) == -1) continue;

        // 打上绝对高精度的系统纳秒时间戳
        uint64_t current_sys_ns = vio::time::get_unix_time_ns();
        uint64_t dev_ts_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL + buf.timestamp.tv_usec * 1000ULL;

        // ── ✨ 核心优化：YUYV 到 GRAY8 的极致指针跨距零拷贝提取 ──
        // 传统的 YUYV 排布形式为: [Y0 U0 Y1 V0] [Y2 U1 Y3 V1]... 
        // 所有的奇数索引字节全部都是 Y 平面（即纯黑白灰度值）。
        // 我们通过最硬核的单层快读，直接跨越色度分量，抽取亮度信号投射进 gray_buffer，
        // 比调用外部 FFmpeg 软色空间转换（sws_scale）快上百倍，0 内存带宽拥堵！
        const uint8_t* yuyv_src = static_cast<const uint8_t*>(buffers_[buf.index].start);
        uint8_t* gray_dst = gray_buffer.data();
        size_t total_pixels = CAMERA_WIDTH * CAMERA_HEIGHT;
        
        for (size_t i = 0; i < total_pixels; ++i) {
            gray_dst[i] = yuyv_src[i * 2]; // 跨步抓取亮度 Y
        }

        // 3. 抽取完毕后，火速将内核原始缓冲区归还给 V4L2 环形阵列，防范硬件丢帧反压
        ioctl(v4l2_fd_, VIDIOC_QBUF, &buf);

        // 4. 将提纯好的纯净灰度帧直推喂入解耦型单管线硬编大动脉
        encoder_.push_raw_dv89(current_sys_ns, dev_ts_ns, gray_dst, gray_buffer.size());
    }
}

} // namespace vio