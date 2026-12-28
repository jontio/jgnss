#ifndef GNSS_SERIAL_PORT_H
#define GNSS_SERIAL_PORT_H

//A serial port: a GNSS module's UART through a USB serial adapter (CH340,
//CP210x, FTDI: /dev/ttyUSB0 on Linux, COM5 on Windows), raw bytes at a
//baud rate, 8 data bits, no parity, 1 stop bit, no flow control. Linux's
//termios (a pseudo terminal works too: the tests), Windows' COM ports.
//
//One thread reads and another may write at the same time. (Windows: the
//port is opened for overlapped I/O, so that they do. Until 3 December it
//wasn't, and a write waited for the read under way, then for the next,
//the reading thread back in before it: an NTRIP caster's corrections
//written to a module took longer to write than to come.)

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gnss {

class SerialPort
{
public:
    SerialPort()=default;
    SerialPort(const SerialPort&)=delete;
    SerialPort &operator=(const SerialPort&)=delete;
    ~SerialPort();
    //name: /dev/ttyUSB0, /dev/serial/by-id/..., COM5 (or \\.\COM12)
    bool open(const std::string &name,int baud,std::string &error);
    bool set_baud(int baud,std::string &error);
    //up to n bytes, waiting up to timeout_ms for the first: the number read
    //(0: none came), -1 if the port has gone (unplugged)
    int read(uint8_t *buf,size_t n,int timeout_ms);
    //all n bytes (waits up to a couple of seconds): false if they couldn't be
    bool write(const uint8_t *data,size_t n);
    void close();
    bool is_open() const;
    const std::string &name() const {return port_name;}
    int baud() const {return port_baud;}

    //the serial ports there are now: each one's name to open, and a
    //description (Linux: /dev/serial/by-id's name for it; Windows: its
    //driver's device, \Device\Silabser0 say)
    struct Info
    {
        std::string name,description;
    };
    static std::vector<Info> list();

private:
    std::string port_name;
    int port_baud=0;
#ifdef _WIN32
    void *h=nullptr;
    void *ev_read=nullptr,*ev_write=nullptr;//(the overlapped read's and write's events)
    int read_timeout=-2;//(the timeout the port has now)
    bool set_timeouts(int read_ms);
#else
    int fd=-1;
#endif
};

}

#endif
