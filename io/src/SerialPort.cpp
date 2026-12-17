#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <termios.h>
#include <cstdlib>
#include <cstdint>
#include <vector>
#include "SerialPort.h"
#include "math_tools.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <poll.h>

namespace {

constexpr std::size_t kFeedbackMedianWindow = 5;
// The 14-Dec logs have no command-angle columns, so use their measured
// target/lost-search jumps as a conservative ceiling. This packet-level
// limiter is intentionally tighter and also covers paths that bypass
// AutoArmor's model slew (lost/suppressed transitions and USB).
constexpr double kTxMaxYawStepDeg = 12.0;
constexpr double kTxMaxPitchStepDeg = 9.0;

// A short median filter removes isolated electrical-control feedback spikes
// without introducing the phase lag of an EKF.  Yaw is treated as circular so
// a sample crossing +/-pi is not interpreted as a huge jump.
class MedianAngleFilter {
public:
    explicit MedianAngleFilter(bool circular) : circular_(circular) {}

    double Push(double sample)
    {
        if (!std::isfinite(sample)) return last_output_;
        samples_.push_back(sample);
        while (samples_.size() > kFeedbackMedianWindow) samples_.pop_front();

        std::vector<double> ordered;
        ordered.reserve(samples_.size());
        if (circular_) {
            for (const double value : samples_) {
                ordered.push_back(sample +
                    std::remainder(value - sample, 2.0 * PI));
            }
        } else {
            ordered.assign(samples_.begin(), samples_.end());
        }
        std::sort(ordered.begin(), ordered.end());
        const double median = ordered[ordered.size() / 2];
        last_output_ = circular_
            ? _std_radian(median)
            : median;
        return last_output_;
    }

private:
    bool circular_;
    std::deque<double> samples_;
    double last_output_ = 0.0;
};

}  // namespace

namespace io
{
bool SerialPort::configure_serial(int fd)
{
    struct termios options;
    
    if (tcgetattr(fd, &options) < 0) 
    {
        std::cerr << "获取串口属性失败" << std::endl;
        return false;
    }

    // 设置波特率
    cfsetispeed(&options, buadrate_);
    cfsetospeed(&options, buadrate_);

    // 8N1配置
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    
    // 硬件流控
    #ifdef CRTSCTS
    options.c_cflag &= ~CRTSCTS;
    #endif
    
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_oflag &= ~OPOST;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    
    if (tcsetattr(fd, TCSANOW, &options) < 0) 
    {
        std::cerr << "设置串口属性失败" << std::endl;
        return false;
    }
    
    tcflush(fd, TCIOFLUSH);
    return true;
}

SerialPort::SerialPort(const char *filename):queue_(5000),file_name_(filename),buadrate_(B115200),DEBUG_SERIAL(false)
{
    data_ahead_.timestamp = std::chrono::steady_clock::now();
    data_behind_.timestamp = std::chrono::steady_clock::now();
    last_receive_time_ = std::chrono::steady_clock::now();
    serial_quit = false;
    {
        std::lock_guard<std::mutex> lock(fd_mutex_);
        fd = open(file_name_, O_RDWR | O_NOCTTY | O_SYNC);
        last_fd = fd;
        if (fd != -1) {
            fcntl(fd, F_SETFL, 0);
            configure_serial(fd);
        }
    }
    read_data();
}

SerialPort::~SerialPort(){
    serial_quit = true;
    if (serial_thread_.joinable())
    serial_thread_.join();
}

// 重启函数
void SerialPort::restart_serial(void)
{
    std::lock_guard<std::mutex> lock(fd_mutex_);
    if (fd >= 0) close(fd);
    fd = open(file_name_, O_RDWR | O_NOCTTY | O_SYNC);
    last_fd = fd;
    if (fd != -1) {
        fcntl(fd, F_SETFL, 0);
        configure_serial(fd);
    }
}

void SerialPort::read_data()
{ 
    serial_thread_=std::thread{[this] {
        tools::logger()->info("serial thread started.");
        constexpr size_t FEEDBACK_FRAME_SIZE = 21;
        MedianAngleFilter yaw_filter(true);
        MedianAngleFilter pitch_filter(false);
        std::vector<unsigned char> stream_buffer;
        stream_buffer.reserve(FEEDBACK_FRAME_SIZE * 4);
        int error_count = 0;
        auto last_timeout_log = std::chrono::steady_clock::time_point{};
        while(!serial_quit){     
            // 使用poll非阻塞检查
            struct pollfd fds[1];
            {
                std::lock_guard<std::mutex> lock(fd_mutex_);
                fds[0].fd = fd;
            }
            fds[0].events = POLLIN;
            
            if (poll(fds, 1, 1) <= 0) {
                if (std::chrono::steady_clock::now() - last_receive_time_ > std::chrono::seconds(5)) {
                    const auto now = std::chrono::steady_clock::now();
                    if (last_timeout_log.time_since_epoch().count() == 0 ||
                        now - last_timeout_log >= std::chrono::seconds(5)) {
                        tools::logger()->warn(
                            "Serial timeout: no feedback for 5 seconds; keeping the last sample");
                        last_timeout_log = now;
                    }
                }
                continue;
            }
            
            // Keep the descriptor used by read identical to the one that was
            // polled.  A reconnect may replace fd between iterations; using
            // the shared member here could read from a newly opened port even
            // though poll() reported readiness for the old descriptor.
            const int active_fd = fds[0].fd;
            unsigned char chunk[FEEDBACK_FRAME_SIZE * 4];
            const long bytes_read = ::read(active_fd, chunk, sizeof(chunk));
            
            if (bytes_read <= 0) {
                if (++error_count > 5) {
                    restart_serial();
                    stream_buffer.clear();
                    error_count = 0;
                }
                continue;
            }
            error_count = 0;
            stream_buffer.insert(
                stream_buffer.end(), chunk, chunk + bytes_read);

            while(true){
                size_t header = 0;
                while(header + 1 < stream_buffer.size() &&
                      !(stream_buffer[header] == 0xAA &&
                        stream_buffer[header + 1] == 0xBB)){
                    ++header;
                }

                if(header + 1 >= stream_buffer.size()){
                    // A trailing 0xAA may be the first byte of the next frame.
                    const bool keep_prefix = !stream_buffer.empty() &&
                        stream_buffer.back() == 0xAA;
                    stream_buffer.clear();
                    if(keep_prefix) stream_buffer.push_back(0xAA);
                    break;
                }
                if(header > 0){
                    stream_buffer.erase(
                        stream_buffer.begin(),
                        stream_buffer.begin() + static_cast<
                            std::vector<unsigned char>::difference_type>(
                                header));
                }
                if(stream_buffer.size() < FEEDBACK_FRAME_SIZE) break;

                // The feedback packet has no footer or CRC.  These fields are
                // the only stable framing checks available in the protocol.
                if(stream_buffer[2] != 0 || stream_buffer[17] > 3){
                    stream_buffer.erase(stream_buffer.begin());
                    continue;
                }

                const unsigned char *read_buffer = stream_buffer.data();
                Data_Save ds;
                ds.timestamp = std::chrono::steady_clock::now();
                const auto decode_i32 = [&](size_t offset) {
                    const uint32_t value =
                        (static_cast<uint32_t>(read_buffer[offset]) << 24) |
                        (static_cast<uint32_t>(read_buffer[offset + 1]) << 16) |
                        (static_cast<uint32_t>(read_buffer[offset + 2]) << 8) |
                        static_cast<uint32_t>(read_buffer[offset + 3]);
                    return static_cast<int32_t>(value);
                };
                const int32_t yaw_ = decode_i32(3);
                const int32_t pit_ = decode_i32(7);
                const int32_t roll_ = decode_i32(11);
                
                // 使用预计算的缩放因子
                static constexpr double SCALE = PI / 180.0 / 10000.0;
                const double raw_yaw = _std_radian(yaw_ * SCALE * 10);
                const double raw_pitch = pit_ * SCALE;
                ds.raw_camera_yaw_angle = raw_yaw;
                ds.raw_camera_pitch_angle = raw_pitch;
                ds.camera_yaw_angle = yaw_filter.Push(raw_yaw);
                ds.camera_pitch_angle = pitch_filter.Push(raw_pitch);
                ds.camera_roll_angle = _std_radian(roll_ * SCALE - PI);
                ds.color = read_buffer[15];
                ds.go_back = read_buffer[16];
                ds.armor_or_buff = read_buffer[17];
                double refree_data = read_buffer[18];
                double pitch4310 = read_buffer[19];
                double dt7 = read_buffer[20];
                tools::logger()->debug("Received data: yaw {:.4f}, pitch {:.4f}, roll {:.4f}, color {}, go_back {}, armor_or_buff {}, refree_data {}, pitch4310 {}, dt7 {}",
                    ds.camera_yaw_angle, ds.camera_pitch_angle, ds.camera_roll_angle, static_cast<int>(ds.color), static_cast<int>(ds.go_back), static_cast<int>(ds.armor_or_buff), refree_data, pitch4310,dt7);
                queue_.push(ds);
                last_receive_time_ = std::chrono::steady_clock::now();
                stream_buffer.erase(
                    stream_buffer.begin(),
                    stream_buffer.begin() + FEEDBACK_FRAME_SIZE);
            }
            
        }
    }};
}

void SerialPort::Query(Data_Save &ds,const time_point &t){
    if(!has_valid_sample_){
        // Never let a missing feedback packet stop image acquisition.  The
        // old blocking pop() here was the source of multi-second UI/gimbal
        // freezes whenever the electrical controller paused its telemetry.
        if(!queue_.pop_for(data_behind_, std::chrono::milliseconds(0))){
            ds = Data_Save{};
            ds.timestamp = t;
            return;
        }
        data_ahead_ = data_behind_;
        has_valid_sample_ = true;
    }
    while(data_behind_.timestamp <= t){
        data_ahead_ = data_behind_;
        // Consume only samples that are already available.  If the newest
        // feedback is older than the camera frame, interpolate to the newest
        // sample (alpha=0.5 with a zero span) instead of waiting indefinitely
        // for a future packet.
        if(!queue_.pop_for(data_behind_, std::chrono::milliseconds(0))) break;
    }
    ds.timestamp = t;
    ds.color = data_behind_.color;
    ds.go_back = data_behind_.go_back;
    ds.armor_or_buff = data_behind_.armor_or_buff;
    const double sample_span = std::chrono::duration<double>(
        data_behind_.timestamp - data_ahead_.timestamp).count();
    double alpha = 0.5;
    if(sample_span > 1e-9){
        alpha = std::clamp(
            std::chrono::duration<double>(
                t - data_ahead_.timestamp).count() / sample_span,
            0.0, 1.0);
    }
    const auto interpolate_angle = [&](double earlier, double later) {
        return _std_radian(
            earlier + alpha * _std_radian(later - earlier));
    };
    ds.camera_yaw_angle = interpolate_angle(
        data_ahead_.camera_yaw_angle, data_behind_.camera_yaw_angle);
    ds.camera_pitch_angle =
        data_ahead_.camera_pitch_angle +
        alpha * (data_behind_.camera_pitch_angle -
                 data_ahead_.camera_pitch_angle);
    ds.raw_camera_yaw_angle = interpolate_angle(
        data_ahead_.raw_camera_yaw_angle,
        data_behind_.raw_camera_yaw_angle);
    ds.raw_camera_pitch_angle =
        data_ahead_.raw_camera_pitch_angle +
        alpha * (data_behind_.raw_camera_pitch_angle -
                 data_ahead_.raw_camera_pitch_angle);
    ds.camera_roll_angle = interpolate_angle(
        data_ahead_.camera_roll_angle, data_behind_.camera_roll_angle);
}

void SerialPort::LimitCommandAngles(struct Data_Get &data)
{
    std::lock_guard<std::mutex> lock(tx_mutex_);
    const auto decode_i32 = [&](std::size_t offset) {
        const uint32_t value =
            (static_cast<uint32_t>(data.raw_data[offset]) << 24) |
            (static_cast<uint32_t>(data.raw_data[offset + 1]) << 16) |
            (static_cast<uint32_t>(data.raw_data[offset + 2]) << 8) |
            static_cast<uint32_t>(data.raw_data[offset + 3]);
        return static_cast<int32_t>(value);
    };
    const auto encode_i32 = [&](std::size_t offset, int32_t value) {
        data.raw_data[offset] = static_cast<u_char>((value >> 24) & 0xff);
        data.raw_data[offset + 1] = static_cast<u_char>((value >> 16) & 0xff);
        data.raw_data[offset + 2] = static_cast<u_char>((value >> 8) & 0xff);
        data.raw_data[offset + 3] = static_cast<u_char>(value & 0xff);
    };

    const int32_t desired_yaw = decode_i32(2);
    const int32_t desired_pitch = decode_i32(6);
    const uint8_t found = data.raw_data[18];
    if(!tx_command_valid_){
        // The first feedback sample is a better seed than zero; if no sample
        // exists yet, zero is safe and the command ramps from there.
        if(has_valid_sample_ && std::isfinite(data_behind_.camera_yaw_angle) &&
           std::isfinite(data_behind_.camera_pitch_angle)){
            tx_last_yaw_ = static_cast<int32_t>(std::lround(
                tools::R2D(data_behind_.camera_yaw_angle) * 1e4));
            tx_last_pitch_ = static_cast<int32_t>(std::lround(
                tools::R2D(data_behind_.camera_pitch_angle) * 1e4));
        }
        tx_command_valid_ = true;
    }

    // A normal target reacquisition starts a new host-owned command stream.
    // Re-seed the packet limiter from the latest filtered feedback instead of
    // replaying the last search/suppressed angle in 9° steps. This complements
    // AutoArmor's slew-state rebase and removes the observed vertical catch-up
    // ramp after LostSearch -> MainTrack.
    if(found == 1 && tx_last_found_ != 1 && has_valid_sample_ &&
       std::isfinite(data_behind_.camera_yaw_angle) &&
       std::isfinite(data_behind_.camera_pitch_angle)){
        tx_last_yaw_ = static_cast<int32_t>(std::lround(
            tools::R2D(data_behind_.camera_yaw_angle) * 1e4));
        tx_last_pitch_ = static_cast<int32_t>(std::lround(
            tools::R2D(data_behind_.camera_pitch_angle) * 1e4));
    }

    const double desired_yaw_deg = desired_yaw * 1e-4;
    const double last_yaw_deg = tx_last_yaw_ * 1e-4;
    const double yaw_delta = std::remainder(
        desired_yaw_deg - last_yaw_deg, 360.0);
    const double limited_yaw_deg = last_yaw_deg + std::clamp(
        yaw_delta, -kTxMaxYawStepDeg, kTxMaxYawStepDeg);
    const double last_pitch_deg = tx_last_pitch_ * 1e-4;
    const double limited_pitch_deg = last_pitch_deg + std::clamp(
        desired_pitch * 1e-4 - last_pitch_deg,
        -kTxMaxPitchStepDeg, kTxMaxPitchStepDeg);
    tx_last_yaw_ = static_cast<int32_t>(std::lround(
        std::remainder(limited_yaw_deg, 360.0) * 1e4));
    tx_last_pitch_ = static_cast<int32_t>(std::lround(
        limited_pitch_deg * 1e4));
    encode_i32(2, tx_last_yaw_);
    encode_i32(6, tx_last_pitch_);
    tx_last_found_ = found;
}

void SerialPort::SendData(struct Data_Get &data)
{
    std::size_t sent = 0;
    bool ok = true;
    LimitCommandAngles(data);
    while(sent < static_cast<std::size_t>(data.size)){
        int active_fd;
        {
            std::lock_guard<std::mutex> lock(fd_mutex_);
            active_fd = fd;
        }
        if(active_fd < 0){
            ok = false;
            break;
        }
        struct pollfd write_fd{active_fd, POLLOUT, 0};
        if(poll(&write_fd, 1, 20) <= 0 ||
           !(write_fd.revents & POLLOUT)){
            ok = false;
            break;
        }
        const ssize_t written = ::write(
            active_fd, data.raw_data + sent,
            static_cast<std::size_t>(data.size) - sent);
        if(written <= 0){
            ok = false;
            break;
        }
        sent += static_cast<std::size_t>(written);
    }

    if(!ok){
        if (DEBUG_SERIAL == true){
            tools::logger()->warn("serial send timeout/error; reconnecting");
        }
        restart_serial();
    } else if (DEBUG_SERIAL == true){
        tools::logger()->info("!!! send data success !!!{}",fd);
    }
}
}
void Data_Get::Vision2Control(int32_t x, int32_t y, uint8_t id, uint8_t found, uint8_t fire)
{
    raw_data[2] = (x >> 24) & 0xff;
    raw_data[3] = (x >> 16) & 0xff;
    raw_data[4] = (x >> 8) & 0xff;
    raw_data[5] = (x >> 0) & 0xff;
    raw_data[6] = (y >> 24) & 0xff;
    raw_data[7] = (y >> 16) & 0xff;
    raw_data[8] = (y >> 8) & 0xff;
    raw_data[9] = (y >> 0) & 0xff;
    raw_data[17] = id;
    raw_data[18] = found;
    raw_data[19] = fire;
    if(found!=0)tools::logger()->debug("Send yaw {:3f} pitch {} found {} fire {}", x*1e-4, y*1e-4,static_cast<int>(found),static_cast<int>(fire));
}

void Data_Get::Nav2Control(int16_t x, int16_t y){
    raw_data[10] = (x >> 8) & 0xff;
    raw_data[11] = (x >> 0) & 0xff;
    raw_data[12] = (y >> 8) & 0xff;
    raw_data[13] = (y >> 0) & 0xff;
}
