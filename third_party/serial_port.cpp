#include "serial_port.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <iostream>

SerialPort::SerialPort(const std::string& device, int baudrate)
    : device_(device)
    , baudrate_(baudrate)
    , fd_(-1)
    , original_tio_{}
{
}

SerialPort::~SerialPort()
{
    close();
}

bool SerialPort::open()
{
    fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd_ < 0) {
        std::cerr << "Eroare la deschiderea portului " << device_
                  << ": " << strerror(errno) << std::endl;
        return false;
    }

    // Dezactivare NDELAY — trece in mod blocat
    fcntl(fd_, F_SETFL, 0);

    // Salvare configurare originala pentru restaurare la close()
    if (tcgetattr(fd_, &original_tio_) < 0) {
        std::cerr << "Nu poate fi citita configurarea descriptorului: "
                  << strerror(errno) << std::endl;
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    if (!initPort()) {
        std::cerr << "Eroare configurare port!" << std::endl;
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    return true;
}

bool SerialPort::initPort()
{
    struct termios config;
    if (tcgetattr(fd_, &config) < 0) {
        std::cerr << "Nu poate fi citita configurarea descriptorului" << std::endl;
        return false;
    }

    // Dezactivare flag-uri de intrare
    // IGNBRK -> ignora conditia de oprire pe intrare
    // BRKINT -> BREAK citeste ca byte null daca IGNBRK nu e setat
    // ICRNL  -> interpreteaza CR ca NL pe intrare
    // INLCR  -> interpreteaza NL ca CR pe intrare
    // PARMRK -> marcheaza bitii cu erori de paritate
    // INPCK  -> activeaza verificarea paritatii
    // ISTRIP -> elimina al optulea bit
    // IXON   -> activeaza XON/XOFF flow control pe iesire
    config.c_iflag &= ~(IXON | BRKINT | PARMRK | IGNBRK | INPCK | ISTRIP | ICRNL);

    // Dezactivare flag-uri pe iesire
    config.c_oflag &= ~(ONLCR | ONOCR | ONLRET | OFILL | OCRNL | OPOST);

    // Configurare control modes: fara paritate, 8 biti date
    config.c_cflag &= ~(PARENB | CSIZE);
    config.c_cflag |= CS8;

    // Dezactivare flag-uri local modes
    config.c_lflag &= ~(ECHO | ICANON | IEXTEN | ISIG | ECHONL);

    // Timeout 1 secunda, minim 1 byte pe citire
    config.c_cc[VTIME] = 10;
    config.c_cc[VMIN]  = 1;

    // Configurare baud rate
    switch (baudrate_) {
    case 9600:
        if (cfsetispeed(&config, B9600) < 0 || cfsetospeed(&config, B9600) < 0) {
            std::cerr << "Baudrate-ul 9600 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    case 19200:
        if (cfsetispeed(&config, B19200) < 0 || cfsetospeed(&config, B19200) < 0) {
            std::cerr << "Baudrate-ul 19200 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    case 57600:
        if (cfsetispeed(&config, B57600) < 0 || cfsetospeed(&config, B57600) < 0) {
            std::cerr << "Baudrate-ul 57600 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    case 115200:
        if (cfsetispeed(&config, B115200) < 0 || cfsetospeed(&config, B115200) < 0) {
            std::cerr << "Baudrate-ul 115200 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    case 230400:
        if (cfsetispeed(&config, B230400) < 0 || cfsetospeed(&config, B230400) < 0) {
            std::cerr << "Baudrate-ul 230400 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    case 921600:
        if (cfsetispeed(&config, B921600) < 0 || cfsetospeed(&config, B921600) < 0) {
            std::cerr << "Baudrate-ul 921600 nu poate fi setat" << std::endl;
            return false;
        }
        break;
    default:
        std::cerr << "Baudrate-ul " << baudrate_ << " nu este suportat" << std::endl;
        return false;
    }

    // Aplica configurarea cu flush pe bufferele I/O
    if (tcsetattr(fd_, TCSAFLUSH, &config) < 0) {
        std::cerr << "Eroare la configurarea descriptorului de fisier: "
                  << strerror(errno) << std::endl;
        return false;
    }

    return true;
}

void SerialPort::close()
{
    if (fd_ >= 0) {
        tcsetattr(fd_, TCSAFLUSH, &original_tio_);
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::isOpen() const
{
    return fd_ >= 0;
}

int SerialPort::read(uint8_t* buffer, size_t size)
{
    return static_cast<int>(::read(fd_, buffer, size));
}

int SerialPort::write(const uint8_t* buffer, size_t size)
{
    // fara tcdrain() — blocheaza thread-ul pana la transmiterea fizica
    // a tuturor octetilor, incompatibil cu cerinte RT.
    // Kernel-ul serial bufereaza intern; la 921600 baud un mesaj MAVLink
    // (~50 bytes) se transmite in ~0.5ms, mult sub perioada de 100ms.
    return static_cast<int>(::write(fd_, buffer, size));
}
