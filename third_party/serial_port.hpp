#pragma once

#include <string>
#include <cstdint>
#include <cstddef>
#include <termios.h>

class SerialPort {
public:
    SerialPort(const std::string& device, int baudrate);
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    bool open();
    void close();
    bool isOpen() const;

    // Returns bytes read, 0 on timeout, <0 on error
    int read(uint8_t* buffer, size_t size);

    // Returns bytes written, <0 on error
    int write(const uint8_t* buffer, size_t size);

    int fd() const { return fd_; }

private:
    bool initPort();

    std::string device_;
    int baudrate_;
    int fd_;
    struct termios original_tio_;
};
