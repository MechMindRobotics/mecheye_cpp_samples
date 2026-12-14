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
 *   contributors may be used to endorse or promote products derived from this
 *   software without specific prior written permission.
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

#include "sample_output.h"

#include <limits>

#include <opencv2/imgcodecs.hpp>

namespace align_depth_sample {

namespace {

std::string appendFilename(const std::string& outputDirectory, const std::string& filename)
{
    const std::string directory = outputDirectory.empty() ? "." : outputDirectory;
    const char lastCharacter = directory.back();
    if (lastCharacter == '/' || lastCharacter == '\\')
        return directory + filename;
    return directory + "/" + filename;
}

} // namespace

OutputPaths makeOutputPaths(const std::string& outputDirectory)
{
    return {appendFilename(outputDirectory, "RegisteredDepthMap.tiff"),
            appendFilename(outputDirectory, "DepthRegisteredTexturedPointCloud.ply")};
}

bool saveRegisteredDepthMap(const mmind::eye::DepthMap& registeredDepth,
                            const std::string& filePath, std::string& errorMessage)
{
    errorMessage.clear();
    if (registeredDepth.isEmpty()) {
        errorMessage = "The registered depth map is empty.";
        return false;
    }
    if (filePath.empty()) {
        errorMessage = "The registered depth-map output path is empty.";
        return false;
    }
    if (registeredDepth.width() > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        registeredDepth.height() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        errorMessage = "The registered depth-map resolution exceeds the OpenCV limit.";
        return false;
    }

    cv::Mat depth32F(static_cast<int>(registeredDepth.height()),
                     static_cast<int>(registeredDepth.width()), CV_32FC1);
    float* outputDepth = depth32F.ptr<float>();
    const std::size_t pixelCount = registeredDepth.width() * registeredDepth.height();
    for (std::size_t index = 0; index < pixelCount; ++index)
        outputDepth[index] = registeredDepth[index].z;

    try {
        if (!cv::imwrite(filePath, depth32F)) {
            errorMessage = "OpenCV could not write the registered depth map: " + filePath;
            return false;
        }
    } catch (const cv::Exception& error) {
        errorMessage =
            "OpenCV failed to write the registered depth map: " + std::string(error.what());
        return false;
    }
    return true;
}

bool saveOrganizedTexturedPointCloud(const mmind::eye::TexturedPointCloud& pointCloud,
                                     const std::string& filePath, std::string& errorMessage)
{
    errorMessage.clear();
    if (pointCloud.isEmpty()) {
        errorMessage = "The textured point cloud is empty.";
        return false;
    }
    if (filePath.empty()) {
        errorMessage = "The textured point-cloud output path is empty.";
        return false;
    }

    const auto status =
        mmind::eye::Frame2DAnd3D::savePointCloud(pointCloud, mmind::eye::FileFormat::PLY, filePath,
                                                 true, mmind::eye::CoordinateUnit::Millimeter);
    if (!status.isOK()) {
        errorMessage = "Failed to write the organized textured point cloud (error " +
                       std::to_string(static_cast<int>(status.errorCode)) +
                       "): " + status.errorDescription;
        return false;
    }
    return true;
}

} // namespace align_depth_sample
