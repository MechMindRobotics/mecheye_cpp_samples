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
With this sample, you can retrieve point clouds in the custom reference frame.
*/

#include <iostream>
#include <thread>
#include <cstdio>
#include <cmath>
#include <chrono>
#include <mutex>
#include "profiler/Profiler.h"
#include "profiler/api_util.h"
#include "profiler/parameters/ScanParameters.h"
#include "profiler/PointCloudTransformation.h"

namespace {
std::mutex kMutex;
bool acquireProfileData(mmind::eye::Profiler& profiler, mmind::eye::ProfileBatch& totalBatch,
                        int captureLineCount, int dataWidth, bool isSoftwareTrigger)
{
    /* Call startAcquisition() to enter the laser profiler into the acquisition ready status, and
    then call triggerSoftware() to start the data acquisition (triggered by software).*/
    std::cout << "Start data acquisition." << std::endl;
    auto status = profiler.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    if (isSoftwareTrigger) {
        status = profiler.triggerSoftware();
        if (!status.isOK()) {
            showError(status);
            return false;
        }
    }

    totalBatch.clear();
    totalBatch.reserve(captureLineCount);
    while (totalBatch.height() < captureLineCount) {
        // Retrieve the profile data
        mmind::eye::ProfileBatch batch(dataWidth);
        status = profiler.retrieveBatchData(batch);
        if (status.isOK()) {
            if (!totalBatch.append(batch))
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        } else {
            showError(status);
            return false;
        }
    }

    std::cout << "Stop data acquisition." << std::endl;
    status = profiler.stopAcquisition();
    if (!status.isOK())
        showError(status);
    return status.isOK();
}

// Define the callback function for retrieving the profile data
void callbackFunc(const mmind::eye::ProfileBatch& batch, void* pUser)
{
    std::unique_lock<std::mutex> lock(kMutex);
    if (!batch.getErrorStatus().isOK()) {
        std::cout << "Error occurred during data acquisition." << std::endl;
        showError(batch.getErrorStatus());
    }
    auto* outPutBatch = static_cast<mmind::eye::ProfileBatch*>(pUser);
    outPutBatch->append(batch);
}

bool acquireProfileDataUsingCallback(mmind::eye::Profiler& profiler,
                                     mmind::eye::ProfileBatch& profileBatch, bool isSoftwareTrigger)
{
    profileBatch.clear();

    // Register the callback function
    auto status = profiler.registerAcquisitionCallback(callbackFunc, &profileBatch);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Call startAcquisition() to enter the laser profiler into the acquisition ready status
    std::cout << "Start data acquisition." << std::endl;
    status = profiler.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Call triggerSoftware() to start the data acquisition
    if (isSoftwareTrigger) {
        status = profiler.triggerSoftware();
        if (!status.isOK()) {
            showError(status);
            return false;
        }
    }

    while (true) {
        std::unique_lock<std::mutex> lock(kMutex);
        if (profileBatch.isEmpty()) {
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        } else
            break;
    }

    std::cout << "Stop data acquisition." << std::endl;
    status = profiler.stopAcquisition();
    if (!status.isOK())
        showError(status);
    return status.isOK();
}

void setParameters(mmind::eye::UserSet& userSet, const mmind::eye::ProfilerParams& params,
                   mmind::eye::e_ProfilerType profilerType)
{
    // Set the "Data Acquisition Trigger Source" parameter to "Software"
    showError(userSet.setEnumValue(params.lineScanTriggerSourceParameterName, "FixedRate"));
    // Set the "Software Trigger Rate" to 1000 Hz
    showError(userSet.setFloatValue(params.lineTriggerRateParameterName, 1000));

    // Set the "Scan Line Count" parameter (the number of lines to be scanned) to 1600
    showError(userSet.setIntValue(params.lineCountParameterName, 1600));
}

// Convert the profile data to an untextured point cloud in the custom reference frame and save it
// to a PLY file.
void convertBatchToPointCloudWithTransformation(
    mmind::eye::ProfileBatch& batch, mmind::eye::UserSet& userSet,
    const mmind::eye::FrameTransformation& coordinateTransformation,
    const mmind::eye::ProfilerParams& params, const mmind::eye::e_ProfilerType profilerType)
{
    if (batch.isEmpty())
        return;
    double xResolution{};
    double yResolution{};
    if (!getResolution(userSet, profilerType, xResolution, yResolution))
        return;

    // // Uncomment the following lines for custom Y Unit
    // // Prompt to enter the desired encoder resolution, which is the travel distance corresponding
    // // to
    // // one quadrature signal.
    // std::cout << "Please enter the desired encoder resolution (integer, unit: μm, min: "
    //  "1, max: 65535): ";
    // while (true) {
    //     std::string str;
    //     std::cin >> str;
    //     if (std::regex_match(str.begin(), str.end(), std::regex{"[0-9]+"})) {
    //         yResolution = atoi(str.c_str());
    //         break;
    //     }
    //     std::cout << "Input invalid! Please enter the desired encoder resolution (integer, unit:
    //     "
    //                  "μm, min: 1, max: 65535): ";
    // }

    int lineScanTriggerSource{};
    auto status =
        userSet.getEnumValue(params.lineScanTriggerSourceParameterName, lineScanTriggerSource);
    if (!status.isOK()) {
        showError(status);
        return;
    }

    bool useEncoderValues = lineScanTriggerSource == 1;

    int triggerInterval{};
    if (useEncoderValues) {
        status = userSet.getIntValue(params.encoderTriggerIntervalParameterName, triggerInterval);
        if (!status.isOK()) {
            showError(status);
            return;
        }
    }

    std::cout << "Save the transformed point cloud." << std::endl;
    showError(mmind::eye::ProfileBatch::saveUntexturedPointCloud(
        transformPointCloud(coordinateTransformation,
                            batch.getUntexturedPointCloud(xResolution, yResolution,
                                                          useEncoderValues, triggerInterval)),
        mmind::eye::FileFormat::PLY, "PointCloud.ply"));
}
} // namespace

int main()
{
    mmind::eye::Profiler profiler;
    if (!findAndConnect(profiler))
        return -1;

    if (!confirmCapture()) {
        profiler.disconnect();
        return -1;
    }

    mmind::eye::UserSet userSet = profiler.currentUserSet();

    // Get profiler type and params
    mmind::eye::e_ProfilerType profilerType{};
    profiler.getProfilerType(profilerType);
    auto params = mmind::eye::getProfilerParams(profilerType);

    if (profilerType == mmind::eye::AIO_PROFILER) {
        userSet.setEnumValue("WorkMode", "ScanMode");
    }

    // Set the parameters
    setParameters(userSet, params, profilerType);

    int dataWidth = 0;
    // Get the number of data points in each profile
    showError(userSet.getIntValue(params.dataPointsParameterName, dataWidth));
    int captureLineCount = 0;
    // Get the current value of the "Scan Line Count" parameter
    showError(userSet.getIntValue(params.lineCountParameterName, captureLineCount));

    // Define a ProfileBatch object to store the profile data
    mmind::eye::ProfileBatch profileBatch(dataWidth);

    int dataAcquisitionTriggerSource{};
    showError(
        userSet.getEnumValue(params.triggerSourceParameterName, dataAcquisitionTriggerSource));
    bool isSoftwareTrigger = dataAcquisitionTriggerSource == 0;

    // Set a large value for CallbackRetrievalTimeout
    if (!params.callbackRetrievalTimeoutParameterName.empty())
        showError(
            userSet.setIntValue(params.callbackRetrievalTimeoutParameterName, 60000));

    if (profilerType == mmind::eye::e_ProfilerType::SPLIT_TYPE_PROFILER) {
        // Split-type profiler: acquire profile data without using callback
        if (!acquireProfileData(profiler, profileBatch, captureLineCount, dataWidth,
                                isSoftwareTrigger))
            return -1;

    } else {
        // AIO profiler: acquire the profile data using the callback function
        if (!acquireProfileDataUsingCallback(profiler, profileBatch, isSoftwareTrigger))
            return -1;
    }

    if (profileBatch.checkFlag(mmind::eye::ProfileBatch::BatchFlag::Incomplete))
        std::cout << "Part of the batch's data is lost, the number of valid profiles is: "
                  << profileBatch.validHeight() << "." << std::endl;

    /*
     * Obtain the rigid body transformation from the camera reference frame to the custom reference
     * frame.
     * The custom reference frame can be adjusted using the "Custom Reference Frame" tool in
     * Mech-Eye Viewer. The rigid body transformations are automatically calculated. Alternatively,
     * you can avoid using the current interface and instead use the rotation and translation
     * methods of FrameTransformation to construct a transformation matrix manually. However, this
     * method is not recommended because it is less intuitive.
     */
    const auto transformation = getTransformationParams(profiler);
    if (!transformation.isValid()) {
        std::cout << "Transformation parameters are not set. Please configure the transformation "
                     "parameters using the custom coordinate system tool in the client."
                  << std::endl;
    }
    // Transform the reference frame, generate the untextured point cloud, and save the point cloud
    convertBatchToPointCloudWithTransformation(profileBatch, userSet, transformation, params,
                                               profilerType);

    // Disconnect from the laser profiler
    profiler.disconnect();
    return 0;
}
