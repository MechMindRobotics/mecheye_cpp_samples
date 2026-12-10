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
 *THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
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
With this sample, you can obtain and save the textured point cloud of a swing line scanner
using streaming acquisition. The acquired data is delivered in incremental batches via a
registered callback, and the final batch (marked as the complete data) carries the full result.
*/

#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/api_util.h"

namespace {
// Context shared between the main thread and the acquisition callback.
struct AcquisitionContext
{
    std::mutex mutex;
    std::condition_variable cv;
    bool finished{false};
    int batchCount{0};
    mmind::eye::FrameData finalFrame;
};

// Callback for retrieving the incremental batches. The batch that reports complete data
// carries the full result of the acquisition and is stored for later use.
void callbackFunc(const mmind::eye::FrameData& frame, void* pUser)
{
    auto* ctx = static_cast<AcquisitionContext*>(pUser);
    std::lock_guard<std::mutex> lock(ctx->mutex);
    ++ctx->batchCount;
    if (frame.isScanComplete()) {
        ctx->finalFrame = frame;
        ctx->finished = true;
        ctx->cv.notify_one();
        if (frame.getErrorStatus().isOK())
            std::cout << "Received the complete data (batch " << ctx->batchCount << ")." << std::endl;
        else
            std::cout << "Warning: this scan has finished and all data has been returned, "
                         "but the data may be incomplete."
                      << std::endl;
    } else {
        std::cout << "Received incremental batch " << ctx->batchCount << "." << std::endl;
    }
}

bool acquireFrameUsingStreamingCallback(mmind::eye::LineScanner& scanner, AcquisitionContext& ctx)
{
    // Register the callback function
    auto status = scanner.registerAcquisitionCallback(callbackFunc, &ctx);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Call startAcquisition() to enter the line scanner into the acquisition ready status
    std::cout << "Start data acquisition." << std::endl;
    status = scanner.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Call triggerSoftware() to start the data acquisition
    status = scanner.triggerSoftware();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Wait until the complete data is received or timeout.
    bool acquired = false;
    {
        std::unique_lock<std::mutex> lock(ctx.mutex);
        acquired = ctx.cv.wait_for(lock, std::chrono::seconds(60), [&ctx] { return ctx.finished; });
        if (!acquired)
            std::cout << "Timed out waiting for the acquisition to complete." << std::endl;
    }

    std::cout << "Stop data acquisition." << std::endl;
    status = scanner.stopAcquisition();
    if (!status.isOK())
        showError(status);
    return acquired && status.isOK();
}
} // namespace

int main()
{
    mmind::eye::LineScanner scanner;
    if (!findAndConnect(scanner))
        return -1;

    auto& userSet = scanner.currentUserSet();
    // Select the scan mode, and then select the preset that produces both 2D texture and 3D data
    showError(userSet.setEnumValue("WorkMode", "ScanMode"));
    showError(userSet.setEnumValue("AcquisitionPreset", "Data3DWithTexture"));

    showError(userSet.setIntValue("ScanTime", 2000));
    showError(userSet.setIntValue("ZNear", 1000));
    showError(userSet.setIntValue("ZFar", 3000));

    // Select streaming acquisition: incremental batches are delivered via the callback,
    // and the final batch is marked as the complete data of the acquisition.
    auto status = scanner.setStreamingAcquire();
    if (!status.isOK()) {
        showError(status);
        scanner.disconnect();
        return -1;
    }

    AcquisitionContext ctx;
    if (!acquireFrameUsingStreamingCallback(scanner, ctx)) {
        scanner.disconnect();
        return -1;
    }

    auto frame2DAnd3D = ctx.finalFrame.get<mmind::eye::FrameDataType::Frame2dAnd3d>();
    if (frame2DAnd3D.isEmpty()) {
        std::cout << "The captured 2D and 3D frame is empty." << std::endl;
        scanner.disconnect();
        return -1;
    }

    const std::string texturedPointCloudFile = "TexturedPointCloud.ply";
    showError(frame2DAnd3D.saveTexturedAlignedPointCloud(mmind::eye::FileFormat::PLY,
                                                           texturedPointCloudFile),
              "Capture and save the textured point cloud: " + texturedPointCloudFile);

    // Disconnect from the line scanner
    scanner.disconnect();
    std::cout << "Disconnected from the line scanner successfully." << std::endl;
    return 0;
}
