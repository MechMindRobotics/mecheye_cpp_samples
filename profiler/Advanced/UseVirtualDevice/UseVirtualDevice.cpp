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
With this sample, you can acquire the profile data stored in a virtual device, generate the
intensity image and depth map, and save the images.
*/

#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include "profiler/VirtualProfiler.h"
#include "profiler/api_util.h"
#include "profiler/parameters/ScanParameters.h"

using namespace mmind::eye;

namespace {
std::mutex kMutex;

// Define the callback function for retrieving the profile data
void callbackFunc(const ProfileBatch& batch, void* pUser)
{
    std::unique_lock<std::mutex> lock(kMutex);
    if (!batch.getErrorStatus().isOK()) {
        std::cout << "Error occurred during data acquisition." << std::endl;
        showError(batch.getErrorStatus());
    }
    auto* outPutBatch = static_cast<ProfileBatch*>(pUser);
    outPutBatch->append(batch);
}

void saveMap(const ProfileBatch& batch, int lineCount, int width, const std::string& path)
{
    if (batch.isEmpty()) {
        std::cout
            << "The depth map cannot be saved because the batch does not contain any profile data."
            << std::endl;
        return;
    }
    cv::imwrite(path, cv::Mat(lineCount, width, CV_32FC1, batch.getDepthMap().data()));
}

void saveIntensity(const ProfileBatch& batch, int lineCount, int width, const std::string& path)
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

bool acquireProfileDataWithoutCallback(VirtualProfiler& profiler)
{
    e_ProfilerType profilerType{};
    auto status = profiler.getVirtualProfilerType(profilerType);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    VirtualUserSet currentUserSet = profiler.currentUserSet();

    int dataPoints = 0;
    std::string dataPointsParameterName{};
    switch (profilerType) {
    case e_ProfilerType::SPLIT_TYPE_PROFILER:
        dataPointsParameterName = scan_settings::DataPointsPerProfile::name;
        break;
    case e_ProfilerType::AIO_PROFILER:
        dataPointsParameterName = "Width";
        break;
    }
    // Get the number of data points in each profile
    status = currentUserSet.getIntValue(dataPointsParameterName, dataPoints);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    int captureLineCount = 0;
    std::string lineCountParameterName{};
    switch (profilerType) {
    case e_ProfilerType::SPLIT_TYPE_PROFILER:
        lineCountParameterName = scan_settings::ScanLineCount::name;
        break;
    case e_ProfilerType::AIO_PROFILER:
        lineCountParameterName = "Height";
        break;
    }
    // Get the value of the "Scan Line Count" parameter
    status = currentUserSet.getIntValue(lineCountParameterName, captureLineCount);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Define a ProfileBatch object to store the profile data
    ProfileBatch profileBatch(dataPoints);

    // Acquire data without using callback
    if (profilerType == e_ProfilerType::AIO_PROFILER) {
        status = currentUserSet.setEnumValue("WorkMode", "ScanMode");
        if (!status.isOK()) {
            showError(status);
            return false;
        }
    }
    status = profiler.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    while (profileBatch.height() < captureLineCount) {
        // Retrieve the profile data
        ProfileBatch batch(dataPoints);
        status = profiler.retrieveBatchData(batch);
        if (status.isOK()) {
            if (!profileBatch.append(batch))
                break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else {
            showError(status);
            break;
        }
    }

    showError(profiler.stopAcquisition());
    std::cout << "Save the depth map and intensity image." << std::endl;
    saveMap(profileBatch, profileBatch.height(), profileBatch.width(), "DepthMap.tiff");
    saveIntensity(profileBatch, profileBatch.height(), profileBatch.width(), "IntensityImage.png");
    return true;
}

bool acquireProfileDataWithCallback(VirtualProfiler& profiler)
{
    e_ProfilerType profilerType{};
    auto status = profiler.getVirtualProfilerType(profilerType);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    VirtualUserSet currentUserSet = profiler.currentUserSet();
    int dataPoints = 0;
    std::string dataPointsParameterName{};
    switch (profilerType) {
    case e_ProfilerType::SPLIT_TYPE_PROFILER:
        dataPointsParameterName = scan_settings::DataPointsPerProfile::name;
        break;
    case e_ProfilerType::AIO_PROFILER:
        dataPointsParameterName = "Width";
        break;
    }
    // Get the number of data points in each profile
    status = currentUserSet.getIntValue(dataPointsParameterName, dataPoints);
    if (!status.isOK()) {
        showError(status);
        return false;
    }
    int captureLineCount = 0;
    std::string lineCountParameterName{};
    switch (profilerType) {
    case e_ProfilerType::SPLIT_TYPE_PROFILER:
        lineCountParameterName = scan_settings::ScanLineCount::name;
        break;
    case e_ProfilerType::AIO_PROFILER:
        lineCountParameterName = "Height";
        break;
    }
    // Get the value of the "Scan Line Count" parameter
    status = currentUserSet.getIntValue(lineCountParameterName, captureLineCount);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Define a ProfileBatch object to store the profile data
    ProfileBatch profileBatch(dataPoints);

    if (profilerType == e_ProfilerType::AIO_PROFILER) {
        status = currentUserSet.setEnumValue("WorkMode", "ScanMode");
        if (!status.isOK()) {
            showError(status);
            return false;
        }
    }

    // Acquire data with the callback function
    status = profiler.registerAcquisitionCallback(callbackFunc, &profileBatch);
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    // Call startAcquisition() to enter the virtual device into the acquisition ready status
    status = profiler.startAcquisition();
    if (!status.isOK()) {
        showError(status);
        return false;
    }

    while (true) {
        std::unique_lock<std::mutex> lock(kMutex);
        if (profileBatch.isEmpty()) {
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        } else
            break;
    }

    showError(profiler.stopAcquisition());
    std::cout << "Save the depth map and intensity image." << std::endl;
    saveMap(profileBatch, profileBatch.height(), profileBatch.width(),
            "DepthMapUsingCallback.tiff");
    saveIntensity(profileBatch, profileBatch.height(), profileBatch.width(),
                  "IntensityImageUsingCallback.png");
    return true;
}

// 虚拟相机测试
int main()
{
    try {
        // Please ensure that the file name is encoded in UTF-8 format.
        VirtualProfiler profiler("test.mraw");

        e_ProfilerType profilerType{};
        auto status = profiler.getVirtualProfilerType(profilerType);
        if (!status.isOK()) {
            showError(status);
            return -1;
        }

        if (profilerType == e_ProfilerType::SPLIT_TYPE_PROFILER) {
            // Split-type profiler: acquire profile data without using callback (retrieve)
            if (!acquireProfileDataWithoutCallback(profiler))
                return -1;
            // if (!acquireProfileDataWithCallback(profiler))
            //     return -1;
        } else {
            // AIO profiler: acquire the profile data using the callback function
            if (!acquireProfileDataWithCallback(profiler))
                return -1;
        }
    } catch (ErrorStatus error) {
        showError(error);
        return -1;
    }
}
