/**
 * @file stm32_bridge_node.cpp
 * @brief 无人机与 STM32 控制板的串口通信桥接节点
 *
 * 功能：
 *   1. 订阅 /e_flight/drop_trigger (std_msgs::Bool)
 *      -> data == true 时向 STM32 发送帧 0xAA 0x01 0x55
 *   2. 独立线程读取串口数据，检测帧 0xAA 0x02 0x55
 *      -> 发布 /e_flight/stm32_ack (std_msgs::Bool) 为 true
 *
 * 串口参数：/dev/ttyUSB0, 115200 baud, 8N1
 *
 * 注：使用 POSIX termios API 而非 ros-noetic-serial 库，
 *     以消除外部依赖，提高可移植性。
 */

#include <ros/ros.h>
#include <std_msgs/Bool.h>

#include <thread>
#include <atomic>
#include <vector>
#include <cstdint>
#include <cstring>
#include <string>

#include <fcntl.h>       // open(), O_RDWR | O_NOCTTY
#include <unistd.h>      // read(), write(), close()
#include <termios.h>     // tcgetattr(), tcsetattr(), cfsetispeed(), etc.
#include <cerrno>        // errno
#include <cstring>       // strerror()

/* ========================================================================== */
/*  Stm32Bridge 类                                                            */
/* ========================================================================== */
class Stm32Bridge
{
public:
    /**
     * @brief 构造函数：初始化串口、ROS 订阅/发布、启动接收线程
     * @param nh             ros::NodeHandle
     * @param port           串口设备路径（默认 /dev/ttyUSB0）
     * @param baudrate       波特率（默认 115200）
     */
    explicit Stm32Bridge(ros::NodeHandle* nh,
                         const std::string& port = "/dev/ttyUSB0",
                         uint32_t baudrate = 115200)
      : running_(true)
      , fd_(-1)
    {
        // ---- 打开并配置串口 ----
        fd_ = openSerialPort(port, baudrate);

        // ---- 发布器：向 ROS 发布 STM32 确认信号 ----
        ack_pub_ = nh->advertise<std_msgs::Bool>("/e_flight/stm32_ack", 10);

        // ---- 订阅器：接收 ROS 投掷触发指令 ----
        drop_trigger_sub_ = nh->subscribe<std_msgs::Bool>(
            "/e_flight/drop_trigger", 10,
            &Stm32Bridge::dropTriggerCallback, this);

        // ---- 启动独立串口接收线程 ----
        recv_thread_ = std::thread(&Stm32Bridge::receiveLoop, this);

        ROS_INFO("[Stm32Bridge] Node initialization complete, receive thread started");
    }

    /** @brief 析构函数：安全退出接收线程并关闭串口 */
    ~Stm32Bridge()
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
            ROS_INFO("[Stm32Bridge] Serial port closed");
        }
    }

    /** @brief 删除拷贝构造与赋值（类内含线程与串口，不可复制） */
    Stm32Bridge(const Stm32Bridge&) = delete;
    Stm32Bridge& operator=(const Stm32Bridge&) = delete;

private:
    /* ================================================================== */
    /*  串口操作（POSIX termios 封装）                                     */
    /* ================================================================== */

    /**
     * @brief 打开并配置串口
     * @param port     设备路径（如 /dev/ttyUSB0）
     * @param baudrate 波特率
     * @return 文件描述符（>= 0 成功，-1 失败）
     */
    int openSerialPort(const std::string& port, uint32_t baudrate)
    {
        // 以读写、非控制终端方式打开
        int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY);
        if (fd < 0)
        {
            ROS_ERROR("[Stm32Bridge] Unable to open serial port %s: %s",
                      port.c_str(), std::strerror(errno));
            return -1;
        }

        // 获取当前终端属性
        struct termios tty;
        std::memset(&tty, 0, sizeof(tty));
        if (tcgetattr(fd, &tty) != 0)
        {
            ROS_ERROR("[Stm32Bridge] tcgetattr failed (%s): %s",
                      port.c_str(), std::strerror(errno));
            close(fd);
            return -1;
        }

        // ---- 配置 8N1 ----
        cfsetospeed(&tty, baudToSpeedT(baudrate));
        cfsetispeed(&tty, baudToSpeedT(baudrate));

        tty.c_cflag &= ~PARENB;      // 无校验
        tty.c_cflag &= ~CSTOPB;      // 1 位停止位
        tty.c_cflag &= ~CSIZE;       // 清除数据位掩码
        tty.c_cflag |=  CS8;         // 8 位数据位

        tty.c_cflag |=  CREAD | CLOCAL;  // 启用接收，忽略 modem 控制线
        tty.c_cflag &= ~CRTSCTS;     // 禁用硬件流控

        // ---- 设置为 raw 模式（禁用任何行处理） ----
        tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);   // 非规范模式
        tty.c_iflag &= ~(IXON | IXOFF | IXANY);           // 禁用软件流控
        tty.c_iflag &= ~(INLCR | ICRNL | IGNCR);          // 禁用回车/换行转换
        tty.c_oflag &= ~OPOST;                             // 原始输出

        // ---- 设置读取超时 ----
        tty.c_cc[VMIN]  = 0;         // 非阻塞读取 (min 0 字节)
        tty.c_cc[VTIME] = 5;         // 500ms 超时 (单位 0.1s)
        // 注意：VTIME=5 表示 0.5s 读取超时

        // 刷新串口缓冲区
        tcflush(fd, TCIOFLUSH);

        // 应用设置
        if (tcsetattr(fd, TCSANOW, &tty) != 0)
        {
            ROS_ERROR("[Stm32Bridge] tcsetattr failed (%s): %s",
                      port.c_str(), std::strerror(errno));
            close(fd);
            return -1;
        }

        ROS_INFO("[Stm32Bridge] Serial port opened successfully: %s @ %d baud, 8N1",
                 port.c_str(), baudrate);
        return fd;
    }

    /**
     * @brief 将整数波特率转换为 termios 速度常量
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
                ROS_WARN("[Stm32Bridge] Unsupported baud rate %d, falling back to 115200",
                         baudrate);
                return B115200;
        }
    }

    /**
     * @brief 向串口写入数据
     * @param data  数据缓冲区
     * @param len   数据长度
     * @return 实际写入字节数，-1 表示失败
     */
    ssize_t serialWrite(const uint8_t* data, size_t len)
    {
        if (fd_ < 0)
        {
            ROS_ERROR("[Stm32Bridge] Serial port not open, cannot write");
            return -1;
        }

        ssize_t written = ::write(fd_, data, len);
        if (written < 0)
        {
            ROS_ERROR("[Stm32Bridge] Serial write failed: %s", std::strerror(errno));
        }
        return written;
    }

    /**
     * @brief 从串口读取数据
     * @param buf  接收缓冲区
     * @param len  期望读取的最大字节数
     * @return 实际读取字节数，0 超时无数据，-1 失败
     */
    ssize_t serialRead(uint8_t* buf, size_t len)
    {
        if (fd_ < 0)
        {
            return -1;
        }

        ssize_t n = ::read(fd_, buf, len);
        if (n < 0)
        {
            // EAGAIN 或 EWOULDBLOCK 不是真正的错误
            if (errno != EAGAIN && errno != EWOULDBLOCK)
            {
                ROS_ERROR_THROTTLE(5, "[Stm32Bridge] Serial read failed: %s",
                                   std::strerror(errno));
            }
        }
        return n;
    }

    /* ================================================================== */
    /*  回调函数                                                           */
    /* ================================================================== */

    /**
     * @brief /e_flight/drop_trigger 回调函数
     *
     * 当 data == true 时，通过串口向 STM32 发送投掷指令帧 0xAA 0x01 0x55。
     * 此回调在 ROS 主线程中执行，不会与接收线程竞争串口（写操作经过系统内核串口驱动缓冲）。
     */
    void dropTriggerCallback(const std_msgs::Bool::ConstPtr& msg)
    {
        if (!msg->data)
        {
            return;  // 仅响应 true
        }

        uint8_t cmd[] = {0xAA, 0x01, 0x55};
        ssize_t written = serialWrite(cmd, sizeof(cmd));

        if (written == static_cast<ssize_t>(sizeof(cmd)))
        {
            ROS_INFO("[Stm32Bridge] Sent drop command frame to STM32: "
                     "0xAA 0x01 0x55");
        }
        else
        {
            ROS_ERROR("[Stm32Bridge] Serial write incomplete: expected %zu bytes, "
                      "actual %zd bytes", sizeof(cmd), written);
        }
    }

    /* ================================================================== */
    /*  串口接收线程（独立线程，不阻塞 ROS 回调）                           */
    /* ================================================================== */

    /**
     * @brief 独立线程：持续读取串口数据，检测 STM32 响应帧
     *
     * 使用逐字节状态机进行帧匹配，可处理帧边界任意对齐场景。
     * 状态机匹配模式：
     *   0xAA 0x02 0x55 -> 发布 stm32_ack = true
     */
    void receiveLoop()
    {
        // 帧匹配状态机
        //   0: 等待起始字节 0xAA
        //   1: 已收到 0xAA，等待第二个字节
        //   2: 已收到 0xAA 0x02，等待第三个字节 0x55
        int match_state = 0;

        while (ros::ok() && running_)
        {
            if (fd_ < 0)
            {
                // 串口未打开，休眠 1 秒后重试
                ROS_WARN_THROTTLE(5, "[Stm32Bridge] Serial port not connected, waiting to retry...");
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }

            uint8_t byte;
            ssize_t n = serialRead(&byte, 1);

            if (n <= 0)
            {
                // 无数据或错误，继续循环
                continue;
            }

            // ---- 帧匹配状态机 ----
            switch (match_state)
            {
                case 0:  // 等待帧起始字节 0xAA
                    if (byte == 0xAA)
                    {
                        match_state = 1;
                    }
                    break;

                case 1:  // 已收到 0xAA，等待第二个字节
                    if (byte == 0x02)   // ACK 帧的第二字节
                    {
                        match_state = 2;
                    }
                    else if (byte == 0xAA)
                    {
                        // 连续 0xAA，可能是接收到新帧的起始，保持在状态 1
                        // 不操作
                    }
                    else
                    {
                        // 匹配失败，复位
                        match_state = 0;
                    }
                    break;

                case 2:  // 已收到 0xAA 0x02，等待第三个字节 0x55
                    if (byte == 0x55)   // ACK 帧的第三字节
                    {
                        // 帧匹配成功！发布 stm32_ack = true
                        std_msgs::Bool ack_msg;
                        ack_msg.data = true;
                        ack_pub_.publish(ack_msg);

                        ROS_INFO("[Stm32Bridge] Received STM32 completion ACK frame: "
                                 "0xAA 0x02 0x55, published stm32_ack");
                    }
                    else if (byte == 0xAA)
                    {
                        // 新帧起始
                        match_state = 1;
                    }
                    else
                    {
                        // 匹配失败
                        match_state = 0;
                    }

                    // 状态机复位，准备处理下一帧
                    match_state = 0;
                    break;

                default:
                    match_state = 0;
                    break;
            }
        }

        ROS_INFO("[Stm32Bridge] Receive thread exited (ros::ok=%d, running=%d)",
                 ros::ok(), running_.load());
    }

    /* ================================================================== */
    /*  成员变量                                                           */
    /* ================================================================== */

    // ---- 串口 ----
    int                                 fd_;                    // 串口文件描述符（-1 表示未打开）

    // ---- ROS 通信 ----
    ros::Publisher                      ack_pub_;               // /e_flight/stm32_ack
    ros::Subscriber                     drop_trigger_sub_;      // /e_flight/drop_trigger

    // ---- 线程 ----
    std::thread                         recv_thread_;           // 串口接收线程
    std::atomic<bool>                   running_;               // 线程运行标志
};

/* ========================================================================== */
/*  main                                                                      */
/* ========================================================================== */

int main(int argc, char** argv)
{
    ros::init(argc, argv, "stm32_bridge_node");
    ros::NodeHandle nh("~");  // 私有句柄，支持参数读取

    // 从参数服务器读取串口配置（可选）
    std::string serial_port;
    int         serial_baud;

    nh.param<std::string>("port", serial_port, "/dev/ttyUSB0");
    nh.param<int>("baudrate", serial_baud, 115200);

    ROS_INFO("=== stm32_bridge_node started ===");
    ROS_INFO("  Serial port: %s", serial_port.c_str());
    ROS_INFO("  Baud rate : %d", serial_baud);

    // 创建 Stm32Bridge 实例
    Stm32Bridge bridge(&nh, serial_port, static_cast<uint32_t>(serial_baud));

    // ROS 回调循环（主线程处理订阅回调，串口读取在独立线程）
    ros::spin();

    return 0;
}