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
With this sample, you can obtain and save intensity images, depth maps simultaneously from multiple
profilers.
*/

#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <future>
#include <iostream>
#include <mutex>
#include <thread>
#include "profiler/Profiler.h"
#include "profiler/api_util.h"
#include "profiler/parameters/ProfileProcessingParameters.h"
#include "profiler/parameters/ProfileExtractionParameters.h"
#include "profiler/parameters/RawImageParameters.h"
#include "profiler/parameters/ScanParameters.h"

namespace {

std::mutex kMutex;
void setTimedExposure(mmind::eye::UserSet& userSet, int exposureTime)
{
    // Set the "Exposure Mode" parameter to "Timed"
    showError(userSet.setEnumValue(
        mmind::eye::brightness_settings::ExposureMode::name, "Timed"));

    // Set the "Exposure Time" parameter to {exposureTime} μs
    showError(
        userSet.setIntValue(mmind::eye::brightness_settings::ExposureTime::name, exposureTime));
}

void setHDRExposure(mmind::eye::UserSet& userSet, int exposureTime, double proportion1,
                    double proportion2, double firstThreshold, double secondThreshold)
{
    // Set the "Exposure Mode" parameter to "HDR"
    showError(userSet.setEnumValue(
        mmind::eye::brightness_settings::ExposureMode::name,
        static_cast<int>(mmind::eye::brightness_settings::ExposureMode::Value::HDR)));

    // Set the total exposure time to {exposureTime} μs
    showError(
        userSet.setIntValue(mmind::eye::brightness_settings::ExposureTime::name, exposureTime));

    // Set the proportion of the first exposure phase to {proportion1}%
    showError(userSet.setFloatValue(
        mmind::eye::brightness_settings::HdrExposureTimeProportion1::name, proportion1));

    // Set the proportion of the first + second exposure phases to {proportion2}% (that is, the
    // second exposure phase occupies {proportion2 - proportion1}%, and the third exposure phase
    // occupies {100 - proportion2}% of the total exposure time)
    showError(userSet.setFloatValue(
        mmind::eye::brightness_settings::HdrExposureTimeProportion2::name, proportion2));

    // Set the first threshold to {firstThreshold}. This limits the maximum grayscale value to
    // {firstThreshold} after the first exposure phase is completed.
    showError(userSet.setFloatValue(mmind::eye::brightness_settings::HdrFirstThreshold::name,
                                    firstThreshold));

    // Set the second threshold to {secondThreshold}. This limits the maximum grayscale value to
    // {secondThreshold} after the second exposure phase is completed.
    showError(userSet.setFloatValue(mmind::eye::brightness_settings::HdrSecondThreshold::name,
                                    secondThreshold));
}

void setEncoderTrigger(
    mmind::eye::UserSet& userSet,
    mmind::eye::trigger_settings::EncoderTriggerDirection::Value triggerDirection,
    mmind::eye::trigger_settings::EncoderTriggerSignalCountingMode::Value triggerSignalCountingMode,
    int triggerInterval)
{
    // Set the "Line Scan Trigger Source" parameter to "Encoder"
    showError(userSet.setEnumValue(
        mmind::eye::trigger_settings::LineScanTriggerSource::name,
        static_cast<int>(mmind::eye::trigger_settings::LineScanTriggerSource::Value::Encoder)));
    // Set the (encoder) "Trigger Direction" parameter to "Both"
    showError(userSet.setEnumValue(mmind::eye::trigger_settings::EncoderTriggerDirection::name,
                                   static_cast<int>(triggerDirection)));
    // Set the (encoder) "Trigger Signal Counting Mode" parameter to "1脳"
    showError(
        userSet.setEnumValue(mmind::eye::trigger_settings::EncoderTriggerSignalCountingMode::name,
                             static_cast<int>(triggerSignalCountingMode)));
    // Set the (encoder) "Trigger Interval" parameter to 10
    showError(userSet.setIntValue(mmind::eye::trigger_settings::EncoderTriggerInterval::name,
                                  triggerInterval));
}

void setParameters(mmind::eye::UserSet& userSet, const mmind::eye::ProfilerParams& params,
                   mmind::eye::e_ProfilerType profilerType)
{
    mmind::eye::setAioWorkMode(userSet, profilerType, "PreviewMode");
    // Preserve multi-lane ROIs; SingleLane parameters are inactive in MultiLane mode.
    bool configureSingleLane = true;
    if (profilerType == mmind::eye::AIO_PROFILER) {
        int laneMode{};
        const auto status = userSet.getEnumValue("LaneMode", laneMode);
        showError(status, {}, "LaneMode");
        configureSingleLane = status.isOK() && laneMode == 0;
    }
    // Set the "Exposure Mode" parameter to "Timed"
    // Set the "Exposure Time" parameter to 100 μs
    setTimedExposure(userSet, 100);

    /*You can also use the HDR exposure mode, in which the laser profiler exposes in three phases
    while acquiring one profile. In this mode, you need to set the total exposure time, the
    proportions of the three exposure phases, as well as the two thresholds of grayscale values. The
    code for setting the relevant parameters for the HDR exposure mode is given in the following
    comments.*/
    // // Set the "Exposure Mode" parameter to "HDR"
    // // Set the total exposure time to 100 μs
    // // Set the proportion of the first exposure phase to 40%
    // // Set the proportion of the first + second exposure phases to 80% (that is, the second
    // // exposure phase occupies 40%, and the third exposure phase occupies 20% of the total
    // // exposure
    // // Set the first threshold to 10. This limits the maximum grayscale value to 10 after the
    // // first exposure phase is completed.
    // // Set the second threshold to 60. This limits the maximum grayscale value to 60 after the
    // // second exposure phase is completed.
    // if (profilerType == mmind::eye::SPLIT_TYPE_PROFILER) {
    //     setHDRExposure(userSet, 100, 40, 80, 10, 60);
    // } else {
    //     // AIO HDR uses its own preset controls, not split-type HDR proportions.
    //     showError(userSet.setEnumValue("ExposureMode", "HDR"));
    //     showError(userSet.setIntValue("ExposureTime", 100));
    //     showError(userSet.setEnumValue("MultiSlopeMode", "Preset1"));
    // }

    // Lambda helpers for cleaner parameter setting
    auto trySetInt = [&](const std::string& name, int v) {
        auto st = userSet.setIntValue(name, v);
        if (!st.isOK())
            showError(st, {}, name);
    };
    auto trySetFloat = [&](const std::string& name, double v) {
        auto st = userSet.setFloatValue(name, v);
        if (!st.isOK())
            showError(st, {}, name);
    };
    auto trySetEnum = [&](const std::string& name, int v) {
        auto st = userSet.setEnumValue(name, v);
        if (!st.isOK())
            showError(st, {}, name);
    };
    auto trySetEnumStr = [&](const std::string& name, const std::string& v) {
        auto st = userSet.setEnumValue(name, v);
        if (!st.isOK())
            showError(st, {}, name);
    };
    // Set brightness and profile extraction parameters.
    if (profilerType == mmind::eye::e_ProfilerType::SPLIT_TYPE_PROFILER) {
        trySetEnumStr(mmind::eye::brightness_settings::AnalogGain::name, "Gain_2");
        trySetEnumStr(mmind::eye::spotSelectionParameterName(profilerType), "Strongest");
        // Enable mean filtering before configuring its dependent window.
        trySetEnumStr(params.filterParameterName, "Mean");
        trySetEnumStr(mmind::eye::profile_processing::MeanFilterWindowSize::name, "WindowSize_2");
        trySetInt(mmind::eye::profile_processing::GapFilling::name, 16);
    } else {
        trySetEnum(mmind::eye::brightness_settings::AnalogGain::name, 2);
        if (configureSingleLane)
            trySetEnumStr(mmind::eye::spotSelectionParameterName(profilerType), "Brightest");
    }
    if (profilerType == mmind::eye::AIO_PROFILER) {
        std::string exposureMode;
        const auto status = userSet.getEnumValue("ExposureMode", exposureMode);
        showError(status, {}, "ExposureMode");
        // HDR already forces manual laser power; this node is only available in Timed.
        if (status.isOK() && exposureMode == "Timed")
            trySetEnumStr("LaserPowerAutoAdjust", "Manual");
    }
    trySetInt(mmind::eye::brightness_settings::LaserPower::name, 100);

    trySetInt(mmind::eye::brightness_settings::DigitalGain::name, 1);
    if (profilerType == mmind::eye::e_ProfilerType::AIO_PROFILER && configureSingleLane)
        trySetEnumStr("SingleLaneDetectionSensitivity", "Custom");
    if (configureSingleLane)
        trySetInt(mmind::eye::minLaserLineWidthParameterName(profilerType), 2);
    if (configureSingleLane)
        trySetInt(mmind::eye::maxLaserLineWidthParameterName(profilerType), 20);

    if (configureSingleLane)
        trySetInt(params.minSpotIntensityParameterName, 51);

    mmind::eye::setAioWorkMode(userSet, profilerType, "ScanMode");
    // Set the "Data Acquisition Trigger Source" parameter to "Software"
    trySetEnumStr(params.triggerSourceParameterName, "Software");

    // // Set the "Data Acquisition Trigger Source" parameter to "External"
    // trySetEnumStr(params.triggerSourceParameterName,
    //               profilerType == mmind::eye::SPLIT_TYPE_PROFILER ? "External" : "Trigger_In");

    trySetEnumStr(params.lineScanTriggerSourceParameterName, "FixedRate");
    trySetFloat(params.lineTriggerRateParameterName, 1000);
    trySetInt(params.lineCountParameterName, 1600);
}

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

void saveDepthMap(const mmind::eye::ProfileBatch& batch, int lineCount, int width,
                  const std::string& path)
{
    if (batch.isEmpty()) {
        std::cout
            << "The depth map cannot be saved because the batch does not contain any profile data."
            << std::endl;
        return;
    }
    cv::imwrite(path, cv::Mat(lineCount, width, CV_32FC1, batch.getDepthMap().data()));
}

void saveIntensityImage(const mmind::eye::ProfileBatch& batch, int lineCount, int width,
                        const std::string& path)
{
    if (batch.isEmpty()) {
        std::cout << "The intensity image cannot be saved because the batch does not contain any "
                     "profile data."
                  << std::endl;
        return;
    }
    cv::imwrite(path, cv::Mat(lineCount, width, CV_8UC1, batch.getIntensityImage().data()));
}
} // namespace

void captureAsync(mmind::eye::Profiler& profiler, std::mutex& m);

int main()
{
    std::vector<mmind::eye::Profiler> profilerList = findAndConnectMultiProfiler();
    std::vector<std::future<void>> container;
    std::mutex m;

    if (profilerList.empty()) {
        std::cout << "No profilers connected." << std::endl;
        return 0;
    }

    if (!confirmCapture()) {
        for (auto& profiler : profilerList)
            profiler.disconnect();
        return 0;
    }

    for (int i = 0; i < profilerList.size(); ++i) {
        container.emplace_back(
            std::async(std::launch::async, captureAsync, std::ref(profilerList[i]), std::ref(m)));
    }

    for (int i = 0; i < profilerList.size(); ++i) {
        container[i].get();
        profilerList[i].disconnect();
    }

    return 0;
}

void captureAsync(mmind::eye::Profiler& profiler, std::mutex& m)
{
    mmind::eye::ProfilerInfo profilerInfo;
    showError(profiler.getProfilerInfo(profilerInfo));
    std::string serialNumber = profilerInfo.sensorSN;

    mmind::eye::UserSet userSet = profiler.currentUserSet();

    // Get profiler type and params
    mmind::eye::e_ProfilerType profilerType{};
    profiler.getProfilerType(profilerType);
    auto params = mmind::eye::getProfilerParams(profilerType);

    // Set the parameters
    setParameters(userSet, params, profilerType);
    int dataWidth = 0;
    // Get the number of data points in each profile
    showError(userSet.getIntValue(params.dataPointsParameterName, dataWidth));
    int captureLineCount = 0;
    // Get the current value of the "Scan Line Count" parameter
    userSet.getIntValue(params.lineCountParameterName, captureLineCount);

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
            return;
    } else {
        // AIO profiler: acquire the profile data using the callback function
        if (!acquireProfileDataUsingCallback(profiler, profileBatch, isSoftwareTrigger))
            return;
    }

    if (profileBatch.checkFlag(mmind::eye::ProfileBatch::BatchFlag::Incomplete))
        std::cout << "Part of the batch's data is lost, the number of valid profiles is: "
                  << profileBatch.validHeight() << "." << std::endl;

    std::unique_lock<std::mutex> lock(m);

    // Save the obtained data with the set filenames.
    std::cout << "Save the depth map and intensity image." << std::endl;
    saveDepthMap(profileBatch, captureLineCount, dataWidth, "DepthMap_" + serialNumber + ".tiff");
    saveIntensityImage(profileBatch, captureLineCount, dataWidth,
                       "IntensityImage_" + serialNumber + ".png");
}
