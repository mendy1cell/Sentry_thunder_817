#include "serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace app_plugin
{

SerialPort::SerialPort(std::string device_path, Direction direction,
                       std::chrono::milliseconds reconnect_interval)
    : device_path_(std::move(device_path)),
      direction_(direction),
      reconnect_interval_(reconnect_interval)
{
}

SerialPort::~SerialPort()
{
    close();
}

bool SerialPort::open()
{
    if (is_open())
        return true;

    const int direction_flags = (direction_ == Direction::Read) ? O_RDONLY : O_WRONLY;
    fd_ = ::open(device_path_.c_str(), direction_flags | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        last_error_ = "open(" + device_path_ + "): " + std::strerror(errno);
        return false;
    }

    if (!apply_termios_once())
    {
        close();
        return false;
    }

    last_error_.clear();
    return true;
}

void SerialPort::close() noexcept
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
    if (last_error_.empty())
        last_error_ = "port closed";
}

bool SerialPort::is_open() const noexcept
{
    return fd_ >= 0;
}

bool SerialPort::apply_termios_once()
{
    // 115200 8N1, raw, no flow control — configured exactly once per open.
    // Single authority: neither ReceiveDecoder nor SendEncoder may tcsetattr
    // on their own (G5, avoids HUPCL/CRTSCTS side effects between the two
    // plugins sharing one physical device).
    termios tty{};
    if (tcgetattr(fd_, &tty) != 0)
    {
        last_error_ = std::string("tcgetattr: ") + std::strerror(errno);
        return false;
    }

    if (cfsetispeed(&tty, B115200) != 0 || cfsetospeed(&tty, B115200) != 0)
    {
        last_error_ = std::string("cfsetispeed/cfsetospeed(115200): ") + std::strerror(errno);
        return false;
    }

    // 8N1
    tty.c_cflag &= ~PARENB; // no parity
    tty.c_cflag &= ~CSTOPB; // 1 stop bit
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8; // 8 data bits

    // No flow control of any kind.
    tty.c_cflag &= ~CRTSCTS;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);

    // Raw mode.
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;

    // Fully non-blocking reads (paired with O_NONBLOCK on the fd).
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0)
    {
        last_error_ = std::string("tcsetattr(115200 8N1): ") + std::strerror(errno);
        return false;
    }

    // Drop any stale bytes buffered before this open.
    ::tcflush(fd_, (direction_ == Direction::Read) ? TCIFLUSH : TCOFLUSH);
    return true;
}

int SerialPort::read(std::uint8_t *dst, std::size_t max_bytes)
{
    if (!is_open())
    {
        last_error_ = "read: port not open";
        return -1;
    }

    ssize_t n;
    do
    {
        n = ::read(fd_, dst, max_bytes);
    } while (n < 0 && errno == EINTR);

    if (n >= 0)
        return static_cast<int>(n);

    if (errno == EAGAIN || errno == EWOULDBLOCK)
        return 0; // nothing available — normal for non-blocking mode

    last_error_ = std::string("read: ") + std::strerror(errno);
    close(); // hard error: force the reconnect state machine to take over
    return -1;
}

int SerialPort::write(const std::uint8_t *src, std::size_t len)
{
    if (!is_open())
    {
        last_error_ = "write: port not open";
        return -1;
    }

    std::size_t total = 0;
    while (total < len)
    {
        ssize_t n = ::write(fd_, src + total, len - total);
        if (n > 0)
        {
            total += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            break; // kernel buffer full: report short write, caller retries
        last_error_ = std::string("write: ") + std::strerror(errno);
        close(); // hard error: force the reconnect state machine to take over
        return -1;
    }
    return static_cast<int>(total);
}

bool SerialPort::update()
{
    if (is_open())
        return true;

    const auto now = std::chrono::steady_clock::now();
    if (now - last_reconnect_attempt_ < reconnect_interval_)
        return false;

    last_reconnect_attempt_ = now;
    // Reopen by path — if the USB device was re-enumerated this keeps failing
    // (ENOENT etc.) at a bounded ~1 Hz rate until the node reappears, matching
    // the rm_serial_driver reopenPort() rhythm (warn, wait 1 s, retry).
    close();
    return open();
}

} // namespace app_plugin
