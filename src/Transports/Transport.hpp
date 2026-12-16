#pragma once 

#include <string>
#include <memory>
#include "../Serialization.hpp"

namespace robot_remote_control {

class Transport {
 public: 
    
    /**
     * @brief receive/send flags
     * NOBLOCK: return immediately when no data is available
     * TIMEOUT: (receive only) wait at most the receive timeout (setReceiveTimeout()) for data,
     *          only for transports that supportsReceiveTimeout(), others may block without limit
     */
    enum Flags {NONE = 0x0, NOBLOCK = 0x1, TIMEOUT = 0x2};

    Transport():supports(UNSET), receiveTimeoutMs(100){};
    virtual ~Transport(){};

    /**
     * @brief send data
     * 
     * @param buf the buffer to send
     * @param Flags flags the flags
     * @return int number of bytes sent
     */
    virtual int send(const std::string& buf, Flags flags = NONE) = 0;

    /**
     * @brief receive data
     * 
     * @param buf buffer to fill on receive
     * @param Flags flags the flags
     * @return int 0 if no data received, size of data otherwise
     */
    virtual int receive(std::string* buf, Flags flags = NONE) = 0;

    /**
     * @brief receive data, also empty messages: receive() returns 0 for those, like when nothing was received
     * (e.g. the reply to a telemetry request of data that was never set)
     *
     * @param buf buffer to fill on receive
     * @param Flags flags the flags
     * @return true if a message was received
     */
    virtual bool receiveMessage(std::string* buf, Flags flags = NONE) {
        return receive(buf, flags) > 0;
    }

    virtual void setSerializationMode(const Serialization::Mode & mode) {
        serialization.setMode(mode);
    }
    virtual Serialization::Mode getSerializationMode() {
        return serialization.getMode();
    }

    Serialization &getSerialization() {
        return serialization;
    }

    enum TransportSupport {UNSET = 0, ROBOTCOMMANDS = 1<<1, ROBOTTELEMETRY = 1<<2, CONTOLLERCOMMANDS = 1<<3, CONTROLLERTELEMETRY = 1<<4};

    virtual bool supportsControlledRobotTelemetry() {
        return supports & ROBOTTELEMETRY;
    }

    virtual bool supportsControlledRobotCommands() {
        return supports & ROBOTCOMMANDS;
    }

    virtual bool supportsRobotControllerTelemetry() {
        return supports & CONTROLLERTELEMETRY;
    }
    
    virtual bool supportsRobotControllerCommands() {
        return supports & CONTOLLERCOMMANDS;
    }

    virtual uint8_t getTransportSupportBitmask(){
        return supports;
    }

    /**
     * @brief whether receive() and receiveMessage() support the TIMEOUT flag
     */
    virtual bool supportsReceiveTimeout() {
        return false;
    }

    /**
     * @brief set the time receive() and receiveMessage() wait at most for data with the TIMEOUT flag
     *
     * @param milliseconds the timeout, 0 does not wait (like NOBLOCK)
     */
    virtual void setReceiveTimeout(const unsigned int &milliseconds) {
        receiveTimeoutMs = milliseconds;
    }

    virtual unsigned int getReceiveTimeout() {
        return receiveTimeoutMs;
    }

 protected:
    uint8_t supports;
    void setTransportSupport(uint8_t supportdef){
        supports = supportdef;
    }

    Serialization serialization;
    unsigned int receiveTimeoutMs;

};
    
typedef std::shared_ptr<Transport> TransportSharedPtr;

}