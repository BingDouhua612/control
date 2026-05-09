/**
 * @file gcs_bridge_node.cpp
 * @brief 通过无线数传接收地面站启动指令的桥接节点
 *
 * 功能：
 *   1. 打开串口 /dev/ttyUSB1 (115200, 8N1) 监听数据流
 *   2. 独立线程逐字节匹配启动帧 0xAA 0xFF 0x55
 *   3. 匹配成功后以 1Hz 频率发布 3 次 /e_flight/gcs_start = true
 *
 * 注：使用 POSIX termios API 实现，无需外部 serial 库依赖。
 *     如需改用 ros-noetic-serial 库，可替换 openSerialPort() / serialRead()。
 */

#include <ros/ros.h>
#include <std_msgs/Bool.h>

#include <thread>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>

#include <fcntl.h>       // open(), O_RDWR | O_NOCTTY
#include <unistd.h>      // read(), write(), close()
#include <termios.h>     // tcgetattr(), tcsetattr(), cfsetispeed(), etc.
#include <cerrno>        // errno
#include <cstring>       // strerror()

/* ========================================================================== */
/*  GcsBridge 类                                                              */
/* ========================================================================== */
class GcsBridge
{
public:
    /**
     * @brief 构造函数：打开串口、创建发布器、启动接收线程
     * @param nh             ros::NodeHandle
     * @param port           串口设备路径（默认 /dev/ttyUSB1）
     * @param baudrate       波特率（默认 115200）
     */
    explicit GcsBridge(ros::NodeHandle* nh,
                       const std::string& port = "/dev/ttyUSB1",
                       uint32_t baudrate = 115200)
      : running_(true)
      , started_(false)
      , fd_(-1)
    {
        // ---- 打开并配置串口 ----
        fd_ = openSerialPort(port, baudrate);

        // ---- 发布器：地面站启动信号 ----
        gcs_start_pub_ = nh->advertise<std_msgs::Bool>("/e_flight/gcs_start", 10);

        // ---- 启动独立串口接收线程 ----
        recv_thread_ = std::thread(&GcsBridge::receiveLoop, this);

        ROS_INFO("[GcsBridge] Node initialization complete, receive thread started");
    }

    /** @brief 析构函数：安全退出线程并关闭串口 */
    ~GcsBridge()
    {
        running_ = false;

        if (recv_thread_.joinable())
        {
            recv_thread_.join();
        }

        if (fd_ >= 0)
        {
            close(fd_);
            fd_ = -1;
            ROS_INFO("[GcsBridge] Serial port closed");
        }
    }

    /** @brief 删除拷贝构造与赋值 */
    GcsBridge(const GcsBridge&) = delete;
    GcsBridge& operator=(const GcsBridge&) = delete;

private:
    /* ================================================================== */
    /*  串口操作（POSIX termios）                                          */
    /* ================================================================== */

    /**
     * @brief 打开并配置串口为 8N1 raw 模式
     * @return 文件描述符（>= 0 成功，-1 失败）
     */
    int openSerialPort(const std::string& port, uint32_t baudrate)
    {
        int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY);
        if (fd < 0)
        {
            ROS_ERROR("[GcsBridge] Unable to open serial port %s: %s",
                      port.c_str(), std::strerror(errno));
            return -1;
        }

        struct termios tty;
        std::memset(&tty, 0, sizeof(tty));
        if (tcgetattr(fd, &tty) != 0)
        {
            ROS_ERROR("[GcsBridge] tcgetattr failed (%s): %s",
                      port.c_str(), std::strerror(errno));
            close(fd);
            return -1;
        }

        // ---- 8N1 配置 ----
        cfsetospeed(&tty, baudToSpeedT(baudrate));
        cfsetispeed(&tty, baudToSpeedT(baudrate));

        tty.c_cflag &= ~PARENB;      // 无校验
        tty.c_cflag &= ~CSTOPB;      // 1 位停止位
        tty.c_cflag &= ~CSIZE;       // 清除数据位掩码
        tty.c_cflag |=  CS8;         // 8 位数据位
        tty.c_cflag |=  CREAD | CLOCAL;
        tty.c_cflag &= ~CRTSCTS;     // 禁用硬件流控

        // ---- raw 模式 ----
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);
        tty.c_iflag &= ~(INLCR | ICRNL | IGNCR);
        tty.c_oflag &= ~OPOST;

        // ---- 读取超时 500ms ----
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 5;         // 500ms (单位 0.1s)

        tcflush(fd, TCIOFLUSH);

        if (tcsetattr(fd, TCSANOW, &tty) != 0)
        {
            ROS_ERROR("[GcsBridge] tcsetattr failed (%s): %s",
                      port.c_str(), std::strerror(errno));
            close(fd);
            return -1;
        }

        ROS_INFO("[GcsBridge] Serial port opened successfully: %s @ %d baud, 8N1",
                 port.c_str(), baudrate);
        return fd;
    }

    /**
     * @brief 整数波特率 -> termios 速度常量
     */
    static speed_t baudToSpeedT(uint32_t baudrate)
    {
        switch (baudrate)
        {
            case 9600:    return B9600;
            case 19200:   return B19200;
            case 38400:   return B38400;
            case 57600:   return B57600;
            case 115200:  return B115200;
            case 230400:  return B230400;
            case 460800:  return B460800;
            case 921600:  return B921600;
            default:
                ROS_WARN("[GcsBridge] Unsupported baud rate %d, falling back to 115200", baudrate);
                return B115200;
        }
    }

    /**
     * @brief 从串口读取数据
     * @return 实际读取字节数，0 超时，-1 失败
     */
    ssize_t serialRead(uint8_t* buf, size_t len)
    {
        if (fd_ < 0) return -1;

        ssize_t n = ::read(fd_, buf, len);
        if (n < 0)
        {
            if (errno != EAGAIN && errno != EWOULDBLOCK)
            {
                ROS_ERROR_THROTTLE(5, "[GcsBridge] Serial read failed: %s",
                                   std::strerror(errno));
            }
        }
        return n;
    }

    /* ================================================================== */
    /*  串口接收线程                                                       */
    /* ================================================================== */

    /**
     * @brief 独立线程：持续读取串口数据，匹配地面站启动帧
     *
     * 启动帧: 0xAA 0xFF 0x55
     * 匹配成功后，以 1Hz 频率发布 3 次 gcs_start = true 以确保主控收到。
     */
    void receiveLoop()
    {
        // 帧匹配状态机
        //   0: 等待 0xAA
        //   1: 已收到 0xAA，等待 0xFF
        //   2: 已收到 0xAA 0xFF，等待 0x55
        int match_state = 0;

        while (ros::ok() && running_)
        {
            if (fd_ < 0)
            {
                ROS_WARN_THROTTLE(5, "[GcsBridge] Serial port not connected, waiting to retry...");
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }

            /* ------- 如果已经收到过启动信号，仍继续监听，但不再重复发布 ------- */
            /* （通过 started_ 标志位控制，但线程继续运行）                      */

            uint8_t byte;
            ssize_t n = serialRead(&byte, 1);

            if (n <= 0)
            {
                continue;
            }

            // ---- 帧匹配状态机 ----
            switch (match_state)
            {
                case 0:  // 等待帧起始 0xAA
                    if (byte == 0xAA)
                    {
                        match_state = 1;
                    }
                    break;

                case 1:  // 已收 0xAA，等待 0xFF
                    if (byte == 0xFF)
                    {
                        match_state = 2;
                    }
                    else if (byte == 0xAA)
                    {
                        // 连续 0xAA，保持在状态 1
                    }
                    else
                    {
                        match_state = 0;
                    }
                    break;

                case 2:  // 已收 0xAA 0xFF，等待 0x55
                    if (byte == 0x55)
                    {
                        // ---- 帧匹配成功！ ----
                        ROS_INFO("[GcsBridge] Received GCS start frame: 0xAA 0xFF 0x55");

                        if (!started_.exchange(true))
                        {
                            // 首次收到，发布 3 次（1Hz）确保主控收到
                            ROS_INFO("[GcsBridge] First start, publishing gcs_start=true (3 times, 1Hz)");
                            publishGcsStartRepeatedly(3, std::chrono::seconds(1));
                        }
                        else
                        {
                            ROS_INFO("[GcsBridge] Duplicate start frame received, ignoring (already started)");
                        }
                    }
                    else if (byte == 0xAA)
                    {
                        match_state = 1;
                    }
                    else
                    {
                        match_state = 0;
                    }

                    match_state = 0;  // 复位
                    break;

                default:
                    match_state = 0;
                    break;
            }
        }

        ROS_INFO("[GcsBridge] Receive thread exited (ros::ok=%d, running=%d)",
                 ros::ok(), running_.load());
    }

    /**
     * @brief 以固定间隔重复发布 gcs_start = true
     * @param times    发布次数
     * @param interval 间隔时长
     */
    void publishGcsStartRepeatedly(int times, std::chrono::seconds interval)
    {
        for (int i = 0; i < times; ++i)
        {
            if (!ros::ok() || !running_)
            {
                break;
            }

            std_msgs::Bool msg;
            msg.data = true;
            gcs_start_pub_.publish(msg);

            ROS_INFO("[GcsBridge] Publishing gcs_start=true (%d/%d)", i + 1, times);

            // 最后一次不必 sleep
            if (i < times - 1)
            {
                std::this_thread::sleep_for(interval);
            }
        }
    }

    /* ================================================================== */
    /*  成员变量                                                           */
    /* ================================================================== */

    int                                 fd_;                    // 串口文件描述符
    ros::Publisher                      gcs_start_pub_;         // /e_flight/gcs_start

    std::thread                         recv_thread_;           // 串口接收线程
    std::atomic<bool>                   running_;               // 线程运行标志
    std::atomic<bool>                   started_;               // 是否已启动（仅发布一次）
};

/* ========================================================================== */
/*  main                                                                      */
/* ========================================================================== */

int main(int argc, char** argv)
{
    ros::init(argc, argv, "gcs_bridge_node");
    ros::NodeHandle nh("~");

    // 从参数服务器读取串口配置
    std::string serial_port;
    int         serial_baud;

    nh.param<std::string>("port", serial_port, "/dev/ttyUSB1");
    nh.param<int>("baudrate", serial_baud, 115200);

    ROS_INFO("=== gcs_bridge_node started ===");
    ROS_INFO("  Serial port: %s", serial_port.c_str());
    ROS_INFO("  Baud rate : %d", serial_baud);

    GcsBridge bridge(&nh, serial_port, static_cast<uint32_t>(serial_baud));

    // 主线程处理 ros spin，串口读取在独立线程
    ros::spin();

    return 0;
}