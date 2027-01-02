//
// CAN device using Linux SocketCAN (can0, vcan0 ...)
//
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <set>
#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <linux/can/raw.h>

#include "cansocket_device.hh"

#define MAX_OQUEUE_SIZE 128       // oldest frame is dropped when full
#define MAX_IQUEUE_SIZE 16        // frames of one id waiting for a sweep
#define MAX_READ        256       // max frames to read in one sweep
#define RETRY_TIME      2000000   // us between attempts to open

XOBJECT_TYPE_BOOTSTRAP(CCanSocketDevice);

CCanSocketDevice::CCanSocketDevice(CExecutor* aExec, CBaseType *aType) :
    CCanDevice(aExec, aType),
    mDescriptor(-1),
    mRevents(this),
    mSource(NULL),
    mLastAttempt(0)
{
    eventPut(aExec,XINDEX(CCanSocketDevice, revents), &mRevents);
    mSource = m1New(CFileSource, aExec);
    m1Retain(CFileSource, mSource);

    connect(XINDEX(CCanSocketDevice,revents),
	    mSource, XINDEX(CFileSource,revents));

    setFlags(ExecuteEverySweep);
}

CCanSocketDevice::~CCanSocketDevice()
{
    if (mDescriptor != -1)
	close(mDescriptor);
    m1Release(CFileSource, mSource);
}

void CCanSocketDevice::start(CExecutor* aExec)
{
    openDevice(aExec);
    mPort.cancel(aExec);
}

void CCanSocketDevice::execute(CExecutor* aExec)
{
    if (mPort.updated()) {
	closeDevice(aExec, CAN_DEVICE_STATE_NONE);
	mLastError = "";
	openDevice(aExec);
    }
    else if (mDescriptor != -1) {
	if (mRevents.updated() && mRevents.value())
	    processInput(aExec);
    }
    else if ((mPort.value() != "") &&
	     ((aExec->cycleTime() - mLastAttempt) > RETRY_TIME))
	openDevice(aExec);

    if (!mInput.empty())
	deliverInput(aExec);

    if (mOutputs.updated() && (mOutputs.value() != NULL)) {
	CCanFrame* canFrame = mOutputs.value();
	struct can_frame frame;
	unsigned int id = canFrame->mId.value();
	int i;

	memset(&frame, 0, sizeof(frame));
	if ((mFormat.value() == CAN_EXTENDED_FRAME_FORMAT) ||
	    (id > CAN_SFF_MASK))
	    frame.can_id = (id & CAN_EFF_MASK) | CAN_EFF_FLAG;
	else
	    frame.can_id = id;
	frame.can_dlc = canFrame->mLength.value();
	if (frame.can_dlc > 8)
	    frame.can_dlc = 8;
	for (i = 0; i < frame.can_dlc; i++)
	    frame.data[i] = canFrame->mData->at(i).b;
	if (mQueue.size() >= MAX_OQUEUE_SIZE)
	    mQueue.pop_front();
	mQueue.push_back(frame);
    }

    if ((mDescriptor != -1) && !mQueue.empty())
	processOutput(aExec);
}

void CCanSocketDevice::openDevice(CExecutor* aExec)
{
    struct sockaddr_can addr;
    int fl;

    mLastAttempt = aExec->cycleTime();
    if (mPort.value() == "")
	return;

    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    if ((addr.can_ifindex = if_nametoindex(mPort.value().c_str())) == 0) {
	failed(aExec, "open", errno);
	return;
    }
    if ((mDescriptor = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
	failed(aExec, "socket", errno);
	return;
    }
    fcntl(mDescriptor, F_SETFD, FD_CLOEXEC);
    if (((fl = fcntl(mDescriptor, F_GETFL, 0)) < 0) ||
	(fcntl(mDescriptor, F_SETFL, fl | O_NONBLOCK) < 0) ||
	(bind(mDescriptor, (struct sockaddr*) &addr, sizeof(addr)) < 0)) {
	failed(aExec, "bind", errno);
	return;
    }
    mSource->setDescriptor(aExec, mDescriptor, POLLIN);
    mState.putValue(aExec, CAN_DEVICE_STATE_OPEN);
    // An interface that is down is reported here
    processInput(aExec);
}

void CCanSocketDevice::closeDevice(CExecutor* aExec, int aState)
{
    if (mDescriptor != -1) {
	mSource->setDescriptor(aExec, -1);
	close(mDescriptor);
	mDescriptor = -1;
    }
    mQueue.clear();   // do not use old frames when the bus is back
    mInput.clear();
    mState.putValue(aExec, aState);
}

// Close and try again later, when the interface may be back
void CCanSocketDevice::failed(CExecutor* aExec, const char* aWhat, int aError)
{
    std::string error = std::string(aWhat) + " error [" +
	strerror(aError) + "]";

    if (error != mLastError) {
	fprintf(stderr, "CCanSocketDevice: %s: %s\n",
		mPort.value().c_str(), error.c_str());
	mLastError = error;
    }
    closeDevice(aExec, CAN_DEVICE_STATE_NODEV);
}

void CCanSocketDevice::processInput(CExecutor* aExec)
{
    struct can_frame frame;
    int i;

    for (i = 0; i < MAX_READ; i++) {
	ssize_t n = read(mDescriptor, &frame, sizeof(frame));

	if (n < 0) {
	    if (errno == EINTR)
		continue;
	    if ((errno != EAGAIN) && (errno != EWOULDBLOCK))
		failed(aExec, "read", errno);
	    return;
	}
	if (n != (ssize_t) sizeof(frame))
	    continue;
	mLastError = "";   // the bus works, report the next error
	if (frame.can_id & (CAN_ERR_FLAG|CAN_RTR_FLAG))
	    continue;      // no data in these
	queueInput(frame);
    }
}

void CCanSocketDevice::processOutput(CExecutor* aExec)
{
    while (!mQueue.empty()) {
	if (write(mDescriptor, &mQueue.front(), sizeof(struct can_frame)) < 0) {
	    // Queue in the driver is full, continue next sweep
	    if ((errno != EAGAIN) && (errno != EWOULDBLOCK) &&
		(errno != ENOBUFS) && (errno != EINTR))
		failed(aExec, "write", errno);
	    return;
	}
	mQueue.pop_front();
    }
}

static unsigned int frameId(const struct can_frame& aFrame)
{
    return aFrame.can_id &
	((aFrame.can_id & CAN_EFF_FLAG) ? CAN_EFF_MASK : CAN_SFF_MASK);
}

// Find the first input frame that match
CCanFrame* CCanSocketDevice::findInput(const struct can_frame& aFrame)
{
    CArray* iArray = at(XINDEX(CCanDevice,inputs)).arr;
    unsigned int id = frameId(aFrame);
    int i;

    for (i = 0; i < (int) iArray->size(); i++) {
	CCanFrame* canFrame = (CCanFrame*) iArray->at(i).o;
	if ((canFrame != NULL) && canFrame->match(id))
	    return canFrame;
    }
    return NULL;
}

// Keep the last MAX_IQUEUE_SIZE frames of each id. The limit is small, a
// frame that is sent faster than we sweep must not show old values.
void CCanSocketDevice::queueInput(const struct can_frame& aFrame)
{
    std::deque<struct can_frame>::iterator iter, oldest = mInput.end();
    int n = 0;

    if (findInput(aFrame) == NULL)
	return;
    for (iter = mInput.begin(); iter != mInput.end(); iter++) {
	if (iter->can_id == aFrame.can_id) {
	    if (n++ == 0)
		oldest = iter;
	}
    }
    if (n >= MAX_IQUEUE_SIZE)
	mInput.erase(oldest);
    mInput.push_back(aFrame);
}

// The scripts see one value per sweep, so an input frame can only be updated
// once. The other frames that match it wait for the next sweep.
void CCanSocketDevice::deliverInput(CExecutor* aExec)
{
    std::deque<struct can_frame> waiting;
    std::set<CCanFrame*> updated;

    while (!mInput.empty()) {
	struct can_frame frame = mInput.front();
	CCanFrame* canFrame = findInput(frame);
	int len = (frame.can_dlc > 8) ? 8 : frame.can_dlc;
	int j;

	mInput.pop_front();
	if (canFrame == NULL)
	    continue;
	if (!updated.insert(canFrame).second) {
	    waiting.push_back(frame);
	    continue;
	}
	canFrame->mId.putValue(aExec, frameId(frame));
	canFrame->mLength.putValue(aExec, len);
	for (j = 0; j < 8; j++)
	    canFrame->mData->put(aExec, j,
				 UByte((j < len) ? frame.data[j] : 0));
    }
    mInput.swap(waiting);
}
