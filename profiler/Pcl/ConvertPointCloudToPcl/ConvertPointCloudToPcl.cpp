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
With this sample, you can obtain the point cloud data from the profiler and convert it to the PCL
data structure.
*/

#include <pcl/point_types.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/io/ply_io.h>
#include <string>
#include <cstddef>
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

    // // Enable outlier removal and adjust the outlier removal intensity.
    // // Set the "EnableOutlierRemoval" parameter to true
    // showError(
    //    userSet.setBoolValue(mmind::eye::profile_processing::EnableOutlierRemoval::name, true));
    // // Set the "OutlierRemovalIntensity" parameter to "VeryLow"
    // showError(userSet.setEnumValue(
    //    mmind::eye::profile_processing::OutlierRemovalIntensity::name,
    //    static_cast<int>(
    //        mmind::eye::profile_processing::OutlierRemovalIntensity::Value::VeryLow)));
    // Lambda helpers for cleaner parameter setting
    auto trySetInt = [&](const std::string& name, int v) {
        auto st = userSet.setIntValue(name, v);
        showError(st, {}, name);
    };
    auto trySetFloat = [&](const std::string& name, double v) {
        auto st = userSet.setFloatValue(name, v);
        showError(st, {}, name);
    };
    auto trySetEnum = [&](const std::string& name, int v) {
        auto st = userSet.setEnumValue(name, v);
        showError(st, {}, name);
    };
    auto trySetEnumStr = [&](const std::string& name, const std::string& v) {
        auto st = userSet.setEnumValue(name, v);
        showError(st, {}, name);
    };
    // Set the "Laser Power" parameter to 100
    if (profilerType == mmind::eye::AIO_PROFILER) {
        std::string exposureMode;
        const auto status = userSet.getEnumValue("ExposureMode", exposureMode);
        showError(status, {}, "ExposureMode");
        // HDR already forces manual laser power; this node is only available in Timed.
        if (status.isOK() && exposureMode == "Timed")
            trySetEnumStr("LaserPowerAutoAdjust", "Manual");
    }
    trySetInt(mmind::eye::brightness_settings::LaserPower::name, 100);
    if (profilerType == mmind::eye::SPLIT_TYPE_PROFILER) {
        trySetEnumStr(mmind::eye::brightness_settings::AnalogGain::name, "Gain_2");
        trySetEnumStr(mmind::eye::spotSelectionParameterName(profilerType), "Strongest");
        // Enable mean filtering before configuring its dependent window.
        trySetEnumStr(params.filterParameterName, "Mean");
        trySetEnumStr(mmind::eye::profile_processing::MeanFilterWindowSize::name, "WindowSize_2");
        // Set the "Gap Filling" parameter to 16
        trySetInt(mmind::eye::profile_processing::GapFilling::name, 16);
    } else {
        trySetEnum(mmind::eye::brightness_settings::AnalogGain::name, 2);
        if (configureSingleLane)
            trySetEnumStr(mmind::eye::spotSelectionParameterName(profilerType), "Brightest");
    }
    // Set the "Digital Gain" parameter to 1
    trySetInt(mmind::eye::brightness_settings::DigitalGain::name, 1);
    if (profilerType == mmind::eye::AIO_PROFILER && configureSingleLane)
        trySetEnumStr("SingleLaneDetectionSensitivity", "Custom");
    if (configureSingleLane)
        trySetInt(mmind::eye::minLaserLineWidthParameterName(profilerType), 2);
    if (configureSingleLane)
        trySetInt(mmind::eye::maxLaserLineWidthParameterName(profilerType), 20);

    // Set the "Minimum Spot Intensity" parameter to 51 (effective for firmware 2.2.1 and below)
    if (configureSingleLane)
        trySetInt(params.minSpotIntensityParameterName, 51);

    mmind::eye::setAioWorkMode(userSet, profilerType, "ScanMode");
    // Set the "Data Acquisition Trigger Source" parameter to "Software"
    trySetEnumStr(params.triggerSourceParameterName, "Software");
    // Set the "Line Scan Trigger Source" parameter to "Fixed rate"
    trySetEnumStr(params.lineScanTriggerSourceParameterName, "FixedRate");
    // Set the "Software Trigger Rate" to 1000 Hz
    trySetFloat(params.lineTriggerRateParameterName, 1000);

    // Set the "Scan Line Count" parameter (the number of lines to be scanned) to 1600
    trySetInt(params.lineCountParameterName, 1600);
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

template <typename T, typename = std::enable_if_t<
                          (std::is_same<T, mmind::eye::ProfileBatch::PointCloud>::value ||
                           std::is_same<T, mmind::eye::ProfileBatch::TexturedPointCloud>::value)>>
bool containsInvalidPoint(const T& cloud)
{
    return std::any_of(
        cloud.data(), cloud.data() + cloud.width() * cloud.height() - 1, [](const auto& point) {
            return std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z) ||
                   std::isinf(point.x) || std::isinf(point.y) || std::isinf(point.z);
        });
}

pcl::PCLPointField createPointField(const std::string& name, uint32_t offset, uint8_t datatype,
                                    uint32_t count)
{
    pcl::PCLPointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = datatype;
    field.count = count;
    return field;
}

void convertToPCL(const mmind::eye::ProfileBatch::PointCloud& cloud,
                  pcl::PointCloud<pcl::PointXYZ>& pclPointCloud)
{
    pcl::PCLPointCloud2 pclCloud2;
    pclCloud2.height = cloud.height();
    pclCloud2.width = cloud.width();
    pclCloud2.point_step = sizeof(mmind::eye::PointXYZ);
    pclCloud2.row_step = sizeof(mmind::eye::PointXYZ) * cloud.width();
    pclCloud2.is_dense = !containsInvalidPoint<mmind::eye::ProfileBatch::PointCloud>(cloud);

    pclCloud2.fields.reserve(3);
    pclCloud2.fields.push_back(createPointField("x", offsetof(mmind::eye::PointXYZ, x),
                                                pcl::PCLPointField::PointFieldTypes::FLOAT32, 1));
    pclCloud2.fields.push_back(createPointField("y", offsetof(mmind::eye::PointXYZ, y),
                                                pcl::PCLPointField::PointFieldTypes::FLOAT32, 1));
    pclCloud2.fields.push_back(createPointField("z", offsetof(mmind::eye::PointXYZ, z),
                                                pcl::PCLPointField::PointFieldTypes::FLOAT32, 1));

    pclCloud2.data.resize(pclCloud2.row_step * cloud.height());
    memcpy(pclCloud2.data.data(),
           reinterpret_cast<uint8_t*>(const_cast<mmind::eye::PointXYZ*>(cloud.data())),
           (pclCloud2.row_step * cloud.height()));
    pcl::fromPCLPointCloud2(pclCloud2, pclPointCloud);
    return;
}

void convertToPCL(const mmind::eye::ProfileBatch::TexturedPointCloud& texturedCloud,
                  pcl::PointCloud<pcl::PointXYZI>& pclTexturedPointCloud)
{
    const auto height = texturedCloud.height();
    const auto width = texturedCloud.width();
    pclTexturedPointCloud.height = height;
    pclTexturedPointCloud.width = width;
    pclTexturedPointCloud.is_dense =
        !containsInvalidPoint<mmind::eye::ProfileBatch::TexturedPointCloud>(texturedCloud);
    pclTexturedPointCloud.points.resize(width * height);

    for (size_t row = 0; row < height; ++row) {
        for (size_t col = 0; col < width; ++col) {
            const mmind::eye::PointXYZI& src = texturedCloud.at(row, col);
            pcl::PointXYZI& dst = pclTexturedPointCloud.at(col, row);

            dst.x = src.x;
            dst.y = src.y;
            dst.z = src.z;
            dst.intensity = src.intensity / 255.0f;
        }
    }

    return;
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

    // Set the parameters
    setParameters(userSet, params, profilerType);

    int dataWidth = 0;
    // Get the number of data points in each profile
    showError(userSet.getIntValue(params.dataPointsParameterName, dataWidth), {},
              params.dataPointsParameterName);
    int captureLineCount = 0;
    // Get the current value of the "Scan Line Count" parameter
    userSet.getIntValue(params.lineCountParameterName, captureLineCount);

    // Define a ProfileBatch object to store the profile data
    mmind::eye::ProfileBatch profileBatch(dataWidth);

    int dataAcquisitionTriggerSource{};
    showError(userSet.getEnumValue(params.triggerSourceParameterName, dataAcquisitionTriggerSource),
              {}, params.triggerSourceParameterName);
    bool isSoftwareTrigger = (dataAcquisitionTriggerSource == 0);

    // Set a large value for CallbackRetrievalTimeout
    if (!params.callbackRetrievalTimeoutParameterName.empty())
        showError(
            userSet.setIntValue(params.callbackRetrievalTimeoutParameterName, 60000));

    // Acquire the profile data using the callback function
    if (!acquireProfileDataUsingCallback(profiler, profileBatch, isSoftwareTrigger))
        return -1;

    if (profileBatch.checkFlag(mmind::eye::ProfileBatch::BatchFlag::Incomplete))
        std::cout << "Part of the batch's data is lost, the number of valid profiles is: "
                  << profileBatch.validHeight() << "." << std::endl;

    const mmind::eye::ProfileBatch::PointCloud pointCloud =
        getUntexturedPointCloud(profileBatch, userSet, profilerType);

    const std::string pointCloudFile = "UntexturedPointCloud.ply";
    pcl::PointCloud<pcl::PointXYZ> pointCloudPCL(pointCloud.width(), pointCloud.height());
    convertToPCL(pointCloud, pointCloudPCL);

    pcl::PLYWriter writer;
    writer.write(pointCloudFile, pointCloudPCL, true);
    std::cout << "The point cloud has: " << pointCloudPCL.width * pointCloudPCL.height
              << " data points." << std::endl;
    std::cout << "Save the untextured point cloud to file: " << pointCloudFile << std::endl;

    const mmind::eye::ProfileBatch::TexturedPointCloud texturedPointCloud =
        getTexturedPointCloud(profileBatch, userSet, profilerType);

    std::string texturedPointCloudFile = "TexturedPointCloud.ply";
    pcl::PointCloud<pcl::PointXYZI> texturedPointCloudPCL(texturedPointCloud.width(),
                                                          texturedPointCloud.height());
    convertToPCL(texturedPointCloud, texturedPointCloudPCL);

    writer.write(texturedPointCloudFile, texturedPointCloudPCL, true);
    std::cout << "The point cloud has: "
              << texturedPointCloudPCL.width * texturedPointCloudPCL.height << " data points."
              << std::endl;
    std::cout << "Save the textured point cloud to file: " << texturedPointCloudFile << std::endl;

    profiler.disconnect();
    return 0;
}
