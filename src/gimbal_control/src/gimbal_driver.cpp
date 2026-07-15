#include "gimbal_control/gimbal_driver.h"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

GimbalDriver::GimbalDriver(const std::string& port, int baudrate, ProtocolType protocol_type)
    : port_(port), baudrate_(baudrate), serial_fd_(-1), 
      connected_(false), current_pan_(0.0), current_tilt_(0.0) {
    createProtocol(protocol_type);
}

GimbalDriver::~GimbalDriver() {
    if (connected_) {
        shutdown();
    }
}

bool GimbalDriver::initialize() {
    if (!openSerialPort()) {
        return false;
    }
    connected_ = true;
    return true;
}

void GimbalDriver::shutdown() {
    // Send stop command before closing
    if (connected_) {
        stopGimbal();
    }
    closeSerialPort();
    connected_ = false;
}

bool GimbalDriver::openSerialPort() {
    serial_fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    
    if (serial_fd_ < 0) {
        std::cerr << "Failed to open port: " << port_ << std::endl;
        return false;
    }
    
    struct termios options;
    tcgetattr(serial_fd_, &options);
    
    // Set baud rate
    speed_t baud = baudrateToFlag(baudrate_);
    cfsetispeed(&options, baud);
    cfsetospeed(&options, baud);
    
    // Set other serial port settings
    options.c_cflag |= (CLOCAL | CREAD);
    options.c_cflag &= ~CSIZE;
    options.c_cflag |= CS8;
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;
    
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    options.c_oflag &= ~OPOST;
    
    // Set read timeout
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;  // 0.1 second timeout
    
    tcsetattr(serial_fd_, TCSANOW, &options);
    tcflush(serial_fd_, TCIOFLUSH);
    
    return true;
}

void GimbalDriver::closeSerialPort() {
    if (serial_fd_ >= 0) {
        close(serial_fd_);
        serial_fd_ = -1;
    }
}

bool GimbalDriver::sendCommand(const std::vector<uint8_t>& cmd) {
    if (serial_fd_ < 0 || cmd.empty()) {
        return false;
    }
    
    ssize_t bytes_written = write(serial_fd_, cmd.data(), cmd.size());
    
    if (bytes_written < 0) {
        std::cerr << "Failed to write to serial port" << std::endl;
        return false;
    }
    
    if (static_cast<size_t>(bytes_written) != cmd.size()) {
        std::cerr << "Incomplete write to serial port" << std::endl;
        return false;
    }
    
    usleep(10000); // 10ms delay
    return true;
}

std::vector<uint8_t> GimbalDriver::readResponse() {
    if (serial_fd_ < 0) {
        return {};
    }
    
    std::vector<uint8_t> buffer(256);
    ssize_t bytes_read = read(serial_fd_, buffer.data(), buffer.size());
    
    if (bytes_read > 0) {
        buffer.resize(bytes_read);
        
        return buffer;
    }
    
    return {};
}

bool GimbalDriver::setPanTilt(double pan, double tilt) {
    if (!connected_ || !protocol_) {
        return false;
    }
    
    // Clamp values to valid range
    pan = (pan < -90) ? -90 : (pan > 90) ? 90 : pan;
    tilt = (tilt < -90) ? -90 : (tilt > 90) ? 90 : tilt;
    
    auto cmd = protocol_->buildPositionCommand(pan, tilt);
    
    if (sendCommand(cmd)) {
        current_pan_ = pan;
        current_tilt_ = tilt;
        
        // Try to read response
        auto response = readResponse();
        if (!response.empty()) {
            double resp_pan, resp_tilt;
            if (protocol_->parseResponse(response, resp_pan, resp_tilt)) {
                current_pan_ = resp_pan;
                current_tilt_ = resp_tilt;
            }
        }
        
        return true;
    }
    return false;
}

bool GimbalDriver::setPanTiltSpeed(double yaw_speed_dps, double pitch_speed_dps) {
    if (!connected_ || !protocol_) {
        std::cerr << "Driver not connected or protocol not initialized" << std::endl;
        return false;
    }
    
    auto cmd = protocol_->buildSpeedCommand(yaw_speed_dps, pitch_speed_dps);
    
    if (sendCommand(cmd)) {
        // Update estimated position (for tracking)
        // In real application, this should be updated from feedback
        return true;
    }
    
    return false;
}

bool GimbalDriver::stopGimbal() {
    if (!connected_ || !protocol_) {
        return false;
    }
    
    auto cmd = protocol_->buildStopCommand();
    return sendCommand(cmd);
}

void GimbalDriver::setProtocol(ProtocolType protocol_type) {
    createProtocol(protocol_type);
}

std::string GimbalDriver::getProtocolName() const {
    if (protocol_) {
        return protocol_->getProtocolName();
    }
    return "None";
}

speed_t GimbalDriver::baudrateToFlag(int baudrate) const {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:
            std::cerr << "Unsupported baudrate: " << baudrate 
                      << ", fallback to 115200" << std::endl;
            return B115200;
    }
}

void GimbalDriver::createProtocol(ProtocolType protocol_type) {
    switch (protocol_type) {
        case ProtocolType::SIMPLE_ASCII:
            protocol_ = std::make_unique<SimpleASCIIProtocol>();
            break;
        case ProtocolType::ASCII:
            protocol_ = std::make_unique<ASCIIProtocol>();
            break;
        case ProtocolType::PELCO_D:
            protocol_ = std::make_unique<PelcoDProtocol>(1);  // Device address 1
            break;
        case ProtocolType::CUSTOM_BINARY:
            protocol_ = std::make_unique<CustomBinaryProtocol>();
            break;
        default:
            protocol_ = std::make_unique<SimpleASCIIProtocol>();
            break;
    }
}
