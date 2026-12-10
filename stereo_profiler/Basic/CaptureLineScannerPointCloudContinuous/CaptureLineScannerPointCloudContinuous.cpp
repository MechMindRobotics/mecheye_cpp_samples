/*******************************************************************************
 *BSD 3-Clause License
 *
 *Copyright (c) 2016-2025, Mech-Mind Robotics Technologies Co., Ltd.
 *All rights reserved.
 *
 *Redistribution and use in source and binary forms, with or without
 *modification, are permitted provided that the following conditions are met:
 *
 *1. Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 *2. Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 *3. Neither the name of the copyright holder nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 *THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 *ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 *FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 *DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 *SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 *OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ******************************************************************************/

/*
With this sample, you can acquire point clouds of a swing line scanner continuously.
The "AcquisitionMode" parameter is set to "Continuous" and the trigger source is software:
after each software trigger, the sample waits until all data of this acquisition has been
received, and then triggers the next acquisition, achieving continuous data acquisition.
*/

#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/api_util.h"

namespace {
// Number of acquisitions to perform in this sample
constexpr int kAcquisitionCount = 3;

// Context shared between the main thread and the acquisition callback.
struct AcquisitionContext
{
    std::mutex mutex;
    std::condition_variable cv;
    bool finished{false};
    mmind::eye::FrameData frame;
};

// Callback for retrieving the frame data of one acquisition.
void callbackFunc(const mmind::eye::FrameData& frame, void* pUser)
{
    auto* ctx = static_cast<AcquisitionContext*>(pUser);
    std::lock_guard<std::mutex> lock(ctx->mutex);
    if (frame.isScanComplete()) {
        ctx->frame = frame;
        ctx->finished = true;
        ctx->cv.notify_one();
        if (frame.getErrorStatus().isOK())
            std::cout << "Received the complete data of this acquisition." << std::endl;
        else
            std::cout << "Warning: this scan has finished and all data has been returned, "
                         "but the data may be incomplete."
                      << std::endl;
    }
}

void restoreModifiedParameters(mmind::eye::UserSet& userSet,
                               const std::string& originalAcquisitionMode,
                               const std::string& originalTriggerSource)
{
    showError(userSet.setEnumValue("AcquisitionMode", originalAcquisitionMode));
    showError(userSet.setEnumValue("TriggerSource", originalTriggerSource));
}

// Triggers one acquisition with software and waits until all data has been received.
// The received frame is copied out while the lock is held, so it can be used safely
// even if the acquisition callback writes the shared context again.
bool triggerOnceAndWaitForFrame(mmind::eye::LineScanner& scanner, AcquisitionContext& ctx,
                                mmind::eye::FrameData& outFrame)
{
    {
        std::lock_guard<std::mutex> lock(ctx.mutex);
        ctx.finished = false;
        ctx.frame = mmind::eye::FrameData{};
    }

    // Call triggerSoftware() to start one round of data acquisition
    auto status = scanner.triggerSoftware();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Wait until all data of this acquisition is received or timeout.
    std::unique_lock<std::mutex> lock(ctx.mutex);
    const bool acquired =
        ctx.cv.wait_for(lock, std::chrono::seconds(60), [&ctx] { return ctx.finished; });
    if (!acquired) {
        std::cout << "Timed out waiting for the acquisition to complete." << std::endl;
        return false;
    }

    outFrame = ctx.frame;
    // An error frame is delivered as an empty FrameData carrying an error status.
    if (outFrame.isEmpty()) {
        std::cout << "The received frame data is empty." << std::endl;
        showError(outFrame.getErrorStatus());
        return false;
    }
    return true;
}
} // namespace

int main()
{
    mmind::eye::LineScanner scanner;
    if (!findAndConnect(scanner))
        return -1;

    auto& userSet = scanner.currentUserSet();
    // Select the scan mode, and then select the 3D-only preset to obtain a LineScannerFrame3D
    showError(userSet.setEnumValue("WorkMode", "ScanMode"));
    showError(userSet.setEnumValue("AcquisitionPreset", "Data3D"));

    // Save the original values of the persistent parameters modified below, so that
    // they can be restored before disconnecting.
    std::string originalAcquisitionMode;
    showError(userSet.getEnumValue("AcquisitionMode", originalAcquisitionMode));
    std::string originalTriggerSource;
    showError(userSet.getEnumValue("TriggerSource", originalTriggerSource));

    // Set the acquisition mode to "Continuous"
    showError(userSet.setEnumValue("AcquisitionMode", "Continuous"));

    // Set the trigger source to software
    showError(userSet.setEnumValue("TriggerSource", "Software"));

    showError(userSet.setIntValue("ScanTime", 2000));
    showError(userSet.setIntValue("ZNear", 1000));
    showError(userSet.setIntValue("ZFar", 3000));

    // Select whole-frame acquisition: the complete frame of each acquisition is delivered at once
    auto status = scanner.setWholeAcquire();
    if (!status.isOK()) {
        showError(status);
        restoreModifiedParameters(userSet, originalAcquisitionMode, originalTriggerSource);
        scanner.disconnect();
        return -1;
    }

    // Register the callback function
    AcquisitionContext ctx;
    status = scanner.registerAcquisitionCallback(callbackFunc, &ctx);
    if (!status.isOK()) {
        showError(status);
        restoreModifiedParameters(userSet, originalAcquisitionMode, originalTriggerSource);
        scanner.disconnect();
        return -1;
    }

    // Call startAcquisition() to enter the line scanner into the acquisition ready status.
    // In continuous mode, startAcquisition() is called only once.
    std::cout << "Start data acquisition." << std::endl;
    status = scanner.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        restoreModifiedParameters(userSet, originalAcquisitionMode, originalTriggerSource);
        scanner.disconnect();
        return -1;
    }

    for (int i = 0; i < kAcquisitionCount; ++i) {
        std::cout << "Acquisition " << i + 1 << " of " << kAcquisitionCount << ": "
                  << "trigger with software." << std::endl;

        // Trigger one acquisition and wait until all data has been received
        mmind::eye::FrameData frame;
        if (!triggerOnceAndWaitForFrame(scanner, ctx, frame)) {
            scanner.stopAcquisition();
            restoreModifiedParameters(userSet, originalAcquisitionMode, originalTriggerSource);
            scanner.disconnect();
            return -1;
        }

        auto frame3D = frame.get<mmind::eye::FrameDataType::Frame3d>();
        if (frame3D.isEmpty()) {
            std::cout << "The captured 3D frame is empty." << std::endl;
            continue;
        }

        const std::string pointCloudFile =
            "PointCloud_" + std::to_string(i + 1) + ".ply";
        showError(frame3D.saveUntexturedAlignedPointCloud(mmind::eye::FileFormat::PLY,
                                                          pointCloudFile),
                  "Capture and save the untextured point cloud: " + pointCloudFile);
    }

    std::cout << "Stop data acquisition." << std::endl;
    status = scanner.stopAcquisition();
    if (!status.isOK())
        showError(status);

    // Restore the persistent parameters modified by this sample
    restoreModifiedParameters(userSet, originalAcquisitionMode, originalTriggerSource);

    // Disconnect from the line scanner
    scanner.disconnect();
    std::cout << "Disconnected from the line scanner successfully." << std::endl;
    return 0;
}
