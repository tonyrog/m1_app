//
// CAN device using Linux SocketCAN (can0, vcan0 ...)
//

#ifndef __CANSOCKET_DEVICE_HH__
#define __CANSOCKET_DEVICE_HH__

#include <deque>
#include <string>
#include <linux/can.h>

#include "can_device.hh"

//
// port is the name of the network interface. The bus speed belongs to the
// interface and is set by the system, canSpeed and portSpeed are not used:
//
//   ip link set can0 up type can bitrate 500000
//
class CCanSocketDevice: public CCanDevice {
public:
    XDERIVED_OBJECT_TYPE(CCanSocketDevice,
			 CCanDevice,
			 "CanSocketDevice",
			 "Linux SocketCAN driver",
			 (CCanSocketDevice_revents),
			 XFIELD(CCanSocketDevice,Q_PUBLIC,revents,
				event_signed_type(),
				"CAN socket event input mask")
	);
public:
    CCanSocketDevice(CExecutor* aExec,
		     CBaseType *aType = CCanSocketDeviceType::singleton());
    ~CCanSocketDevice(void);
    void execute(CExecutor* aExec);
    void start(CExecutor* aExec);

private:
    void openDevice(CExecutor* aExec);
    void closeDevice(CExecutor* aExec, int aState);
    void failed(CExecutor* aExec, const char* aWhat, int aError);
    void processInput(CExecutor* aExec);
    void processOutput(CExecutor* aExec);
    void queueInput(const struct can_frame& aFrame);
    void deliverInput(CExecutor* aExec);
    CCanFrame* findInput(const struct can_frame& aFrame);

    int           mDescriptor;     // CAN socket or -1
    EventSigned   mRevents;        // poll events
    CFileSource*  mSource;         // ties mDescriptor into the poll system
    TimeStamp     mLastAttempt;    // last time we tried to open
    std::string   mLastError;      // to report each error only once
    std::deque<struct can_frame> mQueue;  // frames not yet sent
    std::deque<struct can_frame> mInput;  // frames not yet delivered
};

#endif
