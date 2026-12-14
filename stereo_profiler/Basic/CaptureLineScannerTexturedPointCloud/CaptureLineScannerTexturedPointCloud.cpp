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
With this sample, you can obtain and save the textured point cloud of a swing line scanner.
A callback function is registered to receive the frame at once.
*/

#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/api_util.h"

namespace {
std::mutex kMutex;

// Define the callback function for retrieving the frame data
void callbackFunc(const mmind::eye::FrameData& frame, void* pUser)
{
    std::unique_lock<std::mutex> lock(kMutex);
    auto* outFrame = static_cast<mmind::eye::FrameData*>(pUser);
    *outFrame = frame;
}

bool acquireFrameUsingCallback(mmind::eye::LineScanner& scanner, mmind::eye::FrameData& frame)
{
    // Register the callback function
    auto status = scanner.registerAcquisitionCallback(callbackFunc, &frame);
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

    // Wait until the frame data is received
    while (true) {
        std::unique_lock<std::mutex> lock(kMutex);
        if (frame.isEmpty()) {
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        } else
            break;
    }

    std::cout << "Stop data acquisition." << std::endl;
    status = scanner.stopAcquisition();
    if (!status.isOK())
        showError(status);
    return status.isOK();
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

    // Select whole-frame acquisition: the complete frame is delivered at once
    auto status = scanner.setWholeAcquire();
    if (!status.isOK()) {
        showError(status);
        scanner.disconnect();
        return -1;
    }

    // Define a FrameData object to store the frame data
    mmind::eye::FrameData frame;
    if (!acquireFrameUsingCallback(scanner, frame)) {
        scanner.disconnect();
        return -1;
    }

    auto frame2DAnd3D = frame.get<mmind::eye::FrameDataType::Frame2dAnd3d>();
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
