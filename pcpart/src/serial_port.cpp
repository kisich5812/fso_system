#include "optical_link/serial_transport.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <system_error>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace optical_link {
namespace {

#ifdef _WIN32
[[noreturn]] void serial_error(const char* operation) {
    throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), operation);
}
class NativeSerial final : public IByteStream {
public:
    explicit NativeSerial(const std::string& device) {
        const std::string name = device.starts_with("\\\\.\\") ? device : "\\\\.\\" + device;
        handle_ = CreateFileA(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE) serial_error("Open serial port");
        try {
            DCB settings{};
            settings.DCBlength = sizeof(settings);
            if (!GetCommState(handle_, &settings)) serial_error("GetCommState");
            settings.BaudRate = 921600;
            settings.ByteSize = 8;
            settings.Parity = NOPARITY;
            settings.StopBits = ONESTOPBIT;
            settings.fBinary = TRUE;
            settings.fParity = FALSE;
            settings.fOutxCtsFlow = FALSE;
            settings.fOutxDsrFlow = FALSE;
            settings.fDtrControl = DTR_CONTROL_DISABLE;
            settings.fDsrSensitivity = FALSE;
            settings.fOutX = FALSE;
            settings.fInX = FALSE;
            settings.fErrorChar = FALSE;
            settings.fNull = FALSE;
            settings.fRtsControl = RTS_CONTROL_DISABLE;
            settings.fAbortOnError = FALSE;
            if (!SetCommState(handle_, &settings)) serial_error("SetCommState 921600 8N1");
            COMMTIMEOUTS timeouts{};
            timeouts.ReadIntervalTimeout = MAXDWORD; // Immediate read of available bytes.
            timeouts.WriteTotalTimeoutConstant = 1;
            if (!SetCommTimeouts(handle_, &timeouts)) serial_error("SetCommTimeouts");
        } catch (...) {
            CloseHandle(handle_);
            throw;
        }
    }
    ~NativeSerial() override { CloseHandle(handle_); }
    std::size_t read_some(std::span<Byte> bytes) override {
        DWORD read = 0;
        const auto size = static_cast<DWORD>(std::min<std::size_t>(bytes.size(), MAXDWORD));
        if (!ReadFile(handle_, bytes.data(), size, &read, nullptr)) serial_error("ReadFile serial");
        return read;
    }
    std::size_t write_some(std::span<const Byte> bytes) override {
        DWORD written = 0;
        const auto size = static_cast<DWORD>(std::min<std::size_t>(bytes.size(), MAXDWORD));
        if (!WriteFile(handle_, bytes.data(), size, &written, nullptr)) serial_error("WriteFile serial");
        return written;
    }
private:
    HANDLE handle_ = INVALID_HANDLE_VALUE;
};
#elif defined(__linux__)
[[noreturn]] void serial_error(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}
class NativeSerial final : public IByteStream {
public:
    explicit NativeSerial(const std::string& device) {
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) serial_error("Open serial port");
        try {
            if (tcgetattr(fd_, &original_) != 0) serial_error("tcgetattr");
            auto settings = original_;
            cfmakeraw(&settings);
            settings.c_cflag &= ~static_cast<tcflag_t>(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS | HUPCL);
            settings.c_cflag |= CS8 | CLOCAL | CREAD;
            settings.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY | INPCK | IGNPAR);
            settings.c_cc[VMIN] = 0;
            settings.c_cc[VTIME] = 0;
            if (cfsetispeed(&settings, B921600) != 0 || cfsetospeed(&settings, B921600) != 0) serial_error("Set baud rate");
            if (tcsetattr(fd_, TCSANOW, &settings) != 0) serial_error("tcsetattr 921600 8N1");
            configured_ = true;
        } catch (...) {
            ::close(fd_);
            throw;
        }
    }
    ~NativeSerial() override {
        if (configured_) (void)tcsetattr(fd_, TCSANOW, &original_);
        ::close(fd_);
    }
    std::size_t read_some(std::span<Byte> bytes) override {
        pollfd state{fd_, POLLIN, 0};
        const int ready = ::poll(&state, 1, 0);
        if (ready < 0) { if (errno == EINTR) return 0; serial_error("poll serial"); }
        if ((state.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) throw std::runtime_error("Serial port disconnected");
        const auto read = ::read(fd_, bytes.data(), bytes.size());
        if (read >= 0) return static_cast<std::size_t>(read);
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
        serial_error("read serial");
    }
    std::size_t write_some(std::span<const Byte> bytes) override {
        const auto written = ::write(fd_, bytes.data(), bytes.size());
        if (written >= 0) return static_cast<std::size_t>(written);
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
        serial_error("write serial");
    }
private:
    int fd_ = -1;
    termios original_{};
    bool configured_ = false;
};
#endif
} // namespace

std::unique_ptr<IByteStream> open_serial_port(const std::string& device) {
#if defined(_WIN32) || defined(__linux__)
    return std::make_unique<NativeSerial>(device);
#else
    (void)device;
    throw std::runtime_error("Native serial transport supports Linux and Windows");
#endif
}

} // namespace optical_link
