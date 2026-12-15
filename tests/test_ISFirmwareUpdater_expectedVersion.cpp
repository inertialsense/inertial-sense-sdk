/**
 * @file test_ISFirmwareUpdater_expectedVersion.cpp
 * @brief Tests that a firmware update is reported as failed when the target does not report the version of the image
 *        that was uploaded to it.
 *
 * After an upload the updater waits for the target to answer a version request. If the target answers with a version
 * other than the one it was sent (it kept, or went back to, an old image), the update did not take, and the wait must
 * end in an error rather than accept the answer. These tests drive ISFirmwareUpdater::cmd_WaitFor() directly with a
 * version response already in place, so they need no port, device or firmware image and do not depend on timing.
 *
 * The fixture is a friend of ISFirmwareUpdater (guarded by SDK_UNIT_TEST, see ISFirmwareUpdater.h).
 *
 * @author Tyler Sheffield on 12/9/26.
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include <gtest/gtest.h>

#include "ISDevice.h"
#include "ISFirmwareUpdater.h"
#include "gtest_helpers.h"
#include "util/util.h"

using namespace fwUpdate;

/** Test fixture: an updater with no port or device, aimed at the IMX-5 target, whose wait command the tests drive directly. */
class FwUpdateExpectedVersionTest : public ::testing::Test {
   protected:
    dev_info_t devInfo{};                                                             //!< the device information the updater is constructed with
    ISFwUpdateState state;                                                            //!< the update state the updater reports into
    ISFirmwareUpdater updater{static_cast<port_handle_t>(nullptr), &devInfo, state};  //!< the updater under test

    /** Aims the updater at the IMX-5 target before each test. */
    void SetUp() override { updater.setTarget(TARGET_IMX5); }

    /**
     * Builds a dev_info_t holding only a firmware version.
     * @param major firmwareVer[0]
     * @param minor firmwareVer[1]
     * @param patch firmwareVer[2]
     * @return the populated dev_info_t
     */
    static dev_info_t version(uint8_t major, uint8_t minor, uint8_t patch) {
        dev_info_t info = {};
        info.firmwareVer[0] = major;
        info.firmwareVer[1] = minor;
        info.firmwareVer[2] = patch;
        return info;
    }

    /**
     * Records that an image of the given version was uploaded to the current target.
     * @param imageVersion the version of the uploaded image
     */
    void uploaded(const dev_info_t& imageVersion) { updater.expectedVersions[updater.target] = {imageVersion, utils::DV_BIT_FIRMWARE_VER}; }

    /**
     * Makes the current target answer a version request with the given version.
     * @param reported the version the target reports
     */
    void targetReports(const dev_info_t& reported) {
        updater.remoteDevInfo = reported;
        updater.remoteDevInfoTargetId = updater.target;
        updater.target_devInfo = &updater.remoteDevInfo;
    }

    /**
     * Creates a waitfor command that never re-sends a request and that diverts to a label on timeout.
     * @return the command
     */
    static ISFwUpdaterCmd waitFor() {
        ISFwUpdaterCmd cmd("STEP", "waitfor");
        cmd.args["timeout"] = "1000";
        cmd.args["interval"] = "0";
        cmd.args["on-timeout"] = ":ERROR";
        return cmd;
    }

    /**
     * Runs one pass of the wait command.
     * @param cmd the waitfor command
     */
    void wait(ISFwUpdaterCmd& cmd) { updater.cmd_WaitFor(cmd); }

    /**
     * Runs the first pass of the wait, then forces its timeout to have elapsed and runs it again.
     * @param cmd the waitfor command
     */
    void runUntilTimeout(ISFwUpdaterCmd& cmd) {
        updater.cmd_WaitFor(cmd);
        updater.pingTimeoutExpires = 1;
        updater.cmd_WaitFor(cmd);
    }

    /**
     * @return true if no uploaded version is waiting to be verified
     */
    bool nothingToVerify() const { return updater.expectedVersions.empty(); }
};

TEST_F(FwUpdateExpectedVersionTest, TargetReportingTheUploadedVersion_IsAccepted) {
    uploaded(version(3, 1, 0));
    targetReports(version(3, 1, 0));
    ISFwUpdaterCmd cmd = waitFor();
    wait(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_SUCCESS);
    EXPECT_TRUE(nothingToVerify()) << "a verified version is not checked again";
}

TEST_F(FwUpdateExpectedVersionTest, TargetStillReportingAnOldVersion_IsNotAccepted) {
    uploaded(version(3, 1, 0));
    targetReports(version(3, 2, 0));
    ISFwUpdaterCmd cmd = waitFor();
    wait(cmd);
    EXPECT_NE(cmd.status, ISFwUpdaterCmd::CMD_SUCCESS) << "the old version must not satisfy the wait";
}

TEST_F(FwUpdateExpectedVersionTest, TargetThatNeverReportsTheUploadedVersion_FailsTheUpdate) {
    uploaded(version(3, 1, 0));
    targetReports(version(3, 2, 0));
    ISFwUpdaterCmd cmd = waitFor();
    runUntilTimeout(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_ERROR) << "a mismatch is a failure, not a skipped target";
    EXPECT_NE(cmd.resultMsg.find("3.2.0"), std::string::npos) << cmd.resultMsg;
    EXPECT_NE(cmd.resultMsg.find("3.1.0"), std::string::npos) << cmd.resultMsg;
}

TEST_F(FwUpdateExpectedVersionTest, TargetThatNeverRespondsAfterAnUpload_FailsTheUpdate) {
    uploaded(version(3, 1, 0));
    ISFwUpdaterCmd cmd = waitFor();
    runUntilTimeout(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_ERROR);
    EXPECT_NE(cmd.resultMsg.find("did not respond"), std::string::npos) << cmd.resultMsg;
}

TEST_F(FwUpdateExpectedVersionTest, StaleReplyFromBeforeTheWait_IsNotReportedAsTheTargetsVersion) {
    uploaded(version(3, 1, 0));
    targetReports(version(3, 2, 0));  // left over from an earlier request; no reply has arrived since
    updater.target_devInfo = nullptr;
    ISFwUpdaterCmd cmd = waitFor();
    runUntilTimeout(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_ERROR);
    EXPECT_NE(cmd.resultMsg.find("did not respond"), std::string::npos) << cmd.resultMsg;
    EXPECT_EQ(cmd.resultMsg.find("reports firmware"), std::string::npos) << cmd.resultMsg;
}

TEST_F(FwUpdateExpectedVersionTest, NoUploadToTheTarget_AnyReportedVersionIsAccepted) {
    targetReports(version(3, 2, 0));
    ISFwUpdaterCmd cmd = waitFor();
    wait(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_SUCCESS) << "an upload that was skipped leaves nothing to verify";
}

TEST_F(FwUpdateExpectedVersionTest, NoUploadToTheTarget_AbsentTargetIsStillDivertedNotFailed) {
    ISFwUpdaterCmd cmd = waitFor();
    runUntilTimeout(cmd);
    EXPECT_EQ(cmd.status, ISFwUpdaterCmd::CMD_NOT_EXECUTED) << "an absent target is skipped by its on-timeout label";
}
