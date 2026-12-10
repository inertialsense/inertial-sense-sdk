/**
 * @file test_ISFirmwareUpdater_returnWatch.cpp
 * @brief Pins how ISFirmwareUpdater watches for an updating device to come back on a new port: the cost of a
 *        new port must not grow with the number of devices being updated, and a new port must not disturb a
 *        device that is not being updated.
 *
 * Every updating device needs to notice when its module re-enumerates after a reset. When each updater does its
 * own probe of every new port, N concurrent updates cost N blocking probes per new port, and each probe clears
 * the cached identity of whichever device already holds that port. The tests drive a real PortManager with a
 * fake port factory and count probes through a counting DeviceFactory, so no hardware or network is needed.
 *
 * @author Hephaestus on 2026-12-09
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "DeviceFactory.h"
#include "DeviceManager.h"
#include "ISDevice.h"
#include "ISFirmwareUpdater.h"
#include "PortFactory.h"
#include "PortManager.h"

namespace {

constexpr uint32_t FIRST_SERIAL = 5000;  //!< serial number of the first simulated updating device
constexpr uint8_t IMX_MAJOR = 5;         //!< hardware major version of the simulated devices (IMX-5.0)

/** A comm port that opens instantly and never answers, so a probe of it always fails. */
struct SilentCommPort {
    comm_port_t comm;  //!< must be the first member: a COMM port handle is a comm_port_t*
};

/**
 * Opens the fake port at once.
 *
 * @param port the fake port to open
 * @return PORT_ERROR__NONE
 */
int silentPortOpen(port_handle_t port) {
    portFlagsSet(port, PORT_FLAG__OPENED);
    return PORT_ERROR__NONE;
}

/**
 * Names the fake port.
 *
 * @param port the fake port, unused
 * @return a fixed name
 */
const char* silentPortName(port_handle_t port) {
    (void)port;
    return "silent";
}

/**
 * Allocates a SilentCommPort that passes portIsValid() and reports opened once it is opened.
 *
 * @return the new port, owned by the caller (FakePortFactory::releasePort() frees it)
 */
SilentCommPort* makeSilentPort() {
    auto* p = new SilentCommPort();
    memset(p, 0, sizeof(*p));
    p->comm.base.ptype = PORT_TYPE__COMM;
    p->comm.base.pflags = PORT_FLAG__VALID;
    p->comm.base.portOpen = silentPortOpen;
    p->comm.base.portName = silentPortName;
    portRecalcChksum(p);
    return p;
}

/** Reports the ports it is told to, and hands out SilentCommPorts for them. */
class FakePortFactory : public PortFactory {
   public:
    std::vector<std::string> present;  //!< the port names this factory currently reports
    port_handle_t nextPort = nullptr;  //!< if set, the port handed out by the next bindPort(), instead of a new one

    /**
     * Reports every name in present.
     *
     * @param portCallback receives each port the factory reports
     * @param pattern unused
     * @param pType unused
     */
    void locatePorts(std::function<void(PortFactory*, uint16_t, std::string)> portCallback, const std::string& pattern, uint16_t pType) override {
        (void)pattern;
        (void)pType;
        for (auto& name : present) portCallback(this, PORT_TYPE__COMM, name);
    }
    /**
     * Tells whether a port is still reported.
     *
     * @param pName the port name
     * @param pType unused
     * @return true if pName is in present
     */
    bool validatePort(const std::string& pName, uint16_t pType) override {
        (void)pType;
        return std::find(present.begin(), present.end(), pName) != present.end();
    }
    /**
     * Hands out the port for a newly reported name.
     *
     * @param pName unused
     * @param pType unused
     * @return nextPort if set, otherwise a new SilentCommPort
     */
    port_handle_t bindPort(const std::string& pName, uint16_t pType) override {
        (void)pName;
        (void)pType;
        port_handle_t port = nextPort ? nextPort : (port_handle_t)makeSilentPort();
        nextPort = nullptr;
        return port;
    }
    /**
     * Frees a port this factory handed out.
     *
     * @param port the port to free
     * @return true
     */
    bool releasePort(port_handle_t port) override {
        delete reinterpret_cast<SilentCommPort*>(port);
        return true;
    }
};

/** Counts every attempt to probe a port, and declines each one so no probe ever has to wait for a reply. */
class CountingDeviceFactory : public DeviceFactory {
   public:
    std::atomic<int> probes{0};  //!< number of ports offered for validation

   protected:
    /**
     * Counts the probe and declines it.
     *
     * @param port unused
     * @param hdwId unused
     * @return false, so the port is never validated
     */
    bool onBeginValidation(port_handle_t port, uint16_t hdwId) override {
        (void)port;
        (void)hdwId;
        probes++;
        return false;
    }
};

/**
 * Builds the identity of a simulated IMX-5.0.
 *
 * @param serial the serial number
 * @return the device info
 */
dev_info_t makeImx5Info(uint32_t serial) {
    dev_info_t info = {};
    info.hardwareType = IS_HARDWARE_TYPE_IMX;
    info.hardwareVer[0] = IMX_MAJOR;
    info.serialNumber = serial;
    return info;
}

/** Fixture that gives each test a fresh fake port factory and probe counter, and removes them afterwards. */
class ReturnWatchTest : public ::testing::Test {
   protected:
    FakePortFactory portFactory;                               //!< supplies the ports the test makes appear
    CountingDeviceFactory deviceFactory;                       //!< counts the probes of those ports
    std::vector<std::unique_ptr<ISFwUpdateState>> states;      //!< state objects the updaters report into
    std::vector<std::unique_ptr<ISFirmwareUpdater>> updaters;  //!< the updaters, one per simulated device

    /** Registers the fake port factory and the counting device factory. */
    void SetUp() override {
        PortManager::getInstance().clearPortFactories();
        PortManager::getInstance().addPortFactory(&portFactory);
        DeviceManager::getInstance().clearDeviceFactories();
        DeviceManager::getInstance().addDeviceFactory(&deviceFactory);
    }

    /** Stops every updater, drops the fake ports, and unregisters both factories. */
    void TearDown() override {
        updaters.clear();
        portFactory.present.clear();
        PortManager::getInstance().discoverPorts();  // drops every fake port, releasing it
        PortManager::getInstance().clearPortFactories();
        DeviceManager::getInstance().clearDeviceFactories();
    }

    /**
     * Starts watching on behalf of distinct devices of the same hardware class.
     *
     * @param count the number of updaters to create
     */
    void startUpdaters(int count) {
        for (int i = 0; i < count; i++) {
            states.push_back(std::make_unique<ISFwUpdateState>());
            auto device = std::make_shared<ISDevice>(makeImx5Info(FIRST_SERIAL + i));
            updaters.push_back(std::make_unique<ISFirmwareUpdater>(device, *states.back()));
        }
    }
};

}  // namespace

// A new port is probed once however many devices are updating. With a probe per updater, 64 concurrent updates
// stall port discovery for 64 probes of up to 500 ms each, every time any port appears.
TEST_F(ReturnWatchTest, NewPortIsProbedOnceRegardlessOfUpdaterCount) {
    startUpdaters(8);
    portFactory.present = {"returnwatch-A"};

    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 1) << "8 updaters watching for the same hardware class must share one probe of the new port";
}

// A single updating device still gets its returning module probed, so shared watching must not lose the case
// it exists for.
TEST_F(ReturnWatchTest, SingleUpdaterStillProbesANewPort) {
    startUpdaters(1);
    portFactory.present = {"returnwatch-A"};

    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 1);
}

// Each new port gets its own probe: sharing must not suppress later events.
TEST_F(ReturnWatchTest, EachNewPortIsProbedOnce) {
    startUpdaters(8);
    portFactory.present = {"returnwatch-A"};
    PortManager::getInstance().discoverPorts();
    portFactory.present = {"returnwatch-A", "returnwatch-B"};
    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 2);
}

// Once no device is updating, nothing may keep probing ports: a listener left behind would run for the life of
// the process.
TEST_F(ReturnWatchTest, NoProbesAfterTheLastUpdaterIsGone) {
    startUpdaters(3);
    updaters.clear();
    portFactory.present = {"returnwatch-A"};

    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 0);
}

// Dropping one of several updaters keeps the watch alive for the rest.
TEST_F(ReturnWatchTest, WatchSurvivesOneUpdaterFinishing) {
    startUpdaters(3);
    updaters.erase(updaters.begin());
    portFactory.present = {"returnwatch-A"};

    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 1);
}

// A new port that already belongs to a device that is not being updated is not a returning module. Probing it
// would clear that device's cached identity (run state and firmware version) for nothing, so it must be left
// exactly as it is.
TEST_F(ReturnWatchTest, NewPortHeldByAnUnrelatedDeviceIsLeftAlone) {
    startUpdaters(2);

    port_handle_t port = (port_handle_t)makeSilentPort();
    dev_info_t info = makeImx5Info(FIRST_SERIAL + 1000);
    info.protocolVer[0] = PROTOCOL_VERSION_CHAR0;  // hasDeviceInfo() needs a complete devInfo
    info.hdwRunState = HDW_STATE_APP;
    info.firmwareVer[0] = 2;
    auto unrelated = std::make_shared<ISDevice>(info, port);
    ASSERT_TRUE(DeviceManager::getInstance().registerDevice(unrelated));
    ASSERT_EQ(DeviceManager::getInstance().getDevice(port), unrelated);
    ASSERT_TRUE(unrelated->hasDeviceInfo());

    portFactory.nextPort = port;
    portFactory.present = {"returnwatch-A"};
    PortManager::getInstance().discoverPorts();

    EXPECT_EQ(deviceFactory.probes.load(), 0) << "a port that already has a device must not be probed";
    EXPECT_EQ(unrelated->devInfo.hdwRunState, HDW_STATE_APP) << "the unrelated device's run state must survive";
    EXPECT_EQ(unrelated->devInfo.firmwareVer[0], 2) << "the unrelated device's firmware version must survive";

    DeviceManager::getInstance().releaseDevice(unrelated);
}

// A device that resets during its update comes back on a port that already maps to that device, whose cached
// identity is from before the reset. That port must be revalidated, or the updater never learns the device is back
// and the update times out. Only a port held by some other device is left alone.
TEST_F(ReturnWatchTest, NewPortHeldByTheUpdatingDeviceIsRevalidated) {
    states.push_back(std::make_unique<ISFwUpdateState>());
    dev_info_t info = makeImx5Info(FIRST_SERIAL);
    info.protocolVer[0] = PROTOCOL_VERSION_CHAR0;  // hasDeviceInfo() needs a complete devInfo
    info.hdwRunState = HDW_STATE_APP;
    info.firmwareVer[0] = 2;

    port_handle_t port = (port_handle_t)makeSilentPort();
    auto updating = std::make_shared<ISDevice>(info, port);
    ASSERT_TRUE(DeviceManager::getInstance().registerDevice(updating));
    ASSERT_TRUE(updating->hasDeviceInfo());
    updaters.push_back(std::make_unique<ISFirmwareUpdater>(updating, *states.back()));

    portFactory.nextPort = port;
    portFactory.present = {"returnwatch-A"};
    PortManager::getInstance().discoverPorts();

    // A port that already holds a device is revalidated through that device, not through a factory probe, and
    // a forced revalidation first clears the identity cached from before the reset.
    EXPECT_EQ(updating->devInfo.hdwRunState, HDW_STATE_UNKNOWN) << "the updating device's own port must be revalidated when it returns";
    EXPECT_EQ(updating->devInfo.firmwareVer[0], 0);

    updaters.clear();
    DeviceManager::getInstance().releaseDevice(updating);
}
