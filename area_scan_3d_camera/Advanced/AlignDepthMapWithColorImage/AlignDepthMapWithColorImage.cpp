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

/*
With this sample, you can register a depth map to the texture image plane for cameras that use a
separate 2D camera for texturing (e.g. LSR L, LSR XL, LSR S, DEEP, and ULTRA M). Two outputs are
produced:

  1. A registered depth map with the same resolution as the texture image. Each valid pixel stores
     Z in the texture camera frame. Pixels without a corresponding depth measurement are NaN.
  2. A textured point cloud organized by texture pixels. XYZ is expressed in the depth camera
     frame, and BGR is copied from the same texture pixel.

This is the recommended way to obtain a pixel-aligned (color, depth) pair for downstream tasks
such as deep-learning training pipelines.
*/

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "area_scan_3d_camera/Camera.h"
#include "area_scan_3d_camera/DepthRegistration.h"
#include "area_scan_3d_camera/Frame2DAnd3D.h"
#include "area_scan_3d_camera/Frame3D.h"
#include "area_scan_3d_camera/api_util.h"
#include "sample_options.h"
#include "sample_output.h"

namespace {

void printRegisteredDepthStats(const mmind::eye::DepthMap& textureDepthMap)
{
    size_t validCount = 0;
    float zMin = (std::numeric_limits<float>::max)();
    float zMax = std::numeric_limits<float>::lowest();
    for (size_t i = 0; i < textureDepthMap.width() * textureDepthMap.height(); ++i) {
        const float z = textureDepthMap[i].z;
        if (std::isnan(z))
            continue;
        ++validCount;
        zMin = (std::min)(zMin, z);
        zMax = (std::max)(zMax, z);
    }
    const size_t total = textureDepthMap.width() * textureDepthMap.height();
    std::cout << "Registered depth map resolution: " << textureDepthMap.width() << " x "
              << textureDepthMap.height() << std::endl;
    std::cout << "Valid pixels: " << validCount << " / " << total << " ("
              << (total == 0 ? 0.0 : 100.0 * validCount / total) << "%)" << std::endl;
    if (validCount > 0) {
        std::cout << "Texture-camera Z range: [" << zMin << ", " << zMax << "]" << std::endl;
    }
}

double elapsedMilliseconds(const std::chrono::steady_clock::time_point& start,
                           const std::chrono::steady_clock::time_point& end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

bool checkStatus(const mmind::eye::ErrorStatus& status, const std::string& operation)
{
    if (status.isOK())
        return true;

    std::cout << operation << " failed." << std::endl;
    showError(status);
    return false;
}

class CameraDisconnectGuard
{
public:
    explicit CameraDisconnectGuard(mmind::eye::Camera& camera) : _camera(camera) {}

    ~CameraDisconnectGuard()
    {
        _camera.disconnect();
        std::cout << "Disconnected from the camera successfully." << std::endl;
    }

    CameraDisconnectGuard(const CameraDisconnectGuard&) = delete;
    CameraDisconnectGuard& operator=(const CameraDisconnectGuard&) = delete;

private:
    mmind::eye::Camera& _camera;
};

bool connectCamera(mmind::eye::Camera& camera, const align_depth_sample::SampleOptions& options)
{
    if (options.deviceIp.empty())
        return findAndConnect(camera);

    const auto status = camera.connect(options.deviceIp);
    if (!checkStatus(status, "Connect to the camera at " + options.deviceIp))
        return false;

    std::cout << "Successfully connected to the camera." << std::endl;
    return true;
}

} // namespace

int main(int argc, char* argv[])
{
    std::vector<std::string> arguments;
    arguments.reserve(argc > 1 ? static_cast<std::size_t>(argc - 1) : 0U);
    for (int index = 1; index < argc; ++index)
        arguments.emplace_back(argv[index]);

    align_depth_sample::SampleOptions options;
    std::string argumentError;
    const auto parseResult =
        align_depth_sample::parseSampleOptions(arguments, options, argumentError);
    if (parseResult == align_depth_sample::ParseResult::Help) {
        std::cout << align_depth_sample::sampleUsage();
        return 0;
    }
    if (parseResult == align_depth_sample::ParseResult::Error) {
        std::cerr << "Argument error: " << argumentError << "\n\n"
                  << align_depth_sample::sampleUsage();
        return 2;
    }

    mmind::eye::Camera camera;
    if (!connectCamera(camera, options))
        return 3;

    CameraDisconnectGuard disconnectGuard(camera);

    if (!options.nonInteractive && !confirmCapture3D())
        return 0;

    mmind::eye::Frame2DAnd3D frame2DAnd3D;
    if (!checkStatus(camera.capture2DAnd3D(frame2DAnd3D), "Capture 2D and 3D data"))
        return 4;
    if (frame2DAnd3D.frame2D().isEmpty() || frame2DAnd3D.frame3D().isEmpty()) {
        std::cerr << "The captured 2D or 3D frame is empty." << std::endl;
        return 4;
    }

    const mmind::eye::Color2DImage color2DImage = frame2DAnd3D.frame2D().getColorImage();
    const mmind::eye::DepthMap depthMap = frame2DAnd3D.frame3D().getDepthMap();
    if (color2DImage.isEmpty() || depthMap.isEmpty()) {
        std::cerr << "The captured texture image or depth map is empty." << std::endl;
        return 4;
    }

    mmind::eye::CameraIntrinsics cameraIntrinsics;
    if (!checkStatus(camera.getCameraIntrinsics(cameraIntrinsics), "Get camera intrinsics"))
        return 4;
    printCameraIntrinsics(cameraIntrinsics);

    const auto endToEndStart = std::chrono::steady_clock::now();
    mmind::eye::DepthMap textureDepthMap;
    const auto registrationStart = std::chrono::steady_clock::now();
    const auto registrationStatus = mmind::eye::registerDepthMapToTexture(
        depthMap, mmind::eye::Size{color2DImage.width(), color2DImage.height()}, cameraIntrinsics,
        textureDepthMap);
    const auto registrationEnd = std::chrono::steady_clock::now();
    if (!checkStatus(registrationStatus, "Register the depth map to the texture image"))
        return 5;
    printRegisteredDepthStats(textureDepthMap);

    mmind::eye::TexturedPointCloud texturedPointCloud;
    const auto pointCloudStart = std::chrono::steady_clock::now();
    const auto pointCloudStatus = mmind::eye::getTexturedPointCloudFromTextureDepth(
        textureDepthMap, color2DImage, cameraIntrinsics, texturedPointCloud,
        mmind::eye::TextureDepthPointCloudFrame::DepthCamera);
    const auto pointCloudEnd = std::chrono::steady_clock::now();
    if (!checkStatus(pointCloudStatus, "Generate the depth-registered textured point cloud"))
        return 5;

    const double officialRegistrationMilliseconds =
        elapsedMilliseconds(registrationStart, registrationEnd);
    const double officialPointCloudMilliseconds =
        elapsedMilliseconds(pointCloudStart, pointCloudEnd);
    const double officialEndToEndMilliseconds = elapsedMilliseconds(endToEndStart, pointCloudEnd);
    std::cout << "Depth registration time: " << officialRegistrationMilliseconds << " ms"
              << std::endl;
    std::cout << "Textured point cloud generation time: " << officialPointCloudMilliseconds << " ms"
              << std::endl;
    std::cout << "Registration end-to-end time: " << officialEndToEndMilliseconds << " ms"
              << std::endl;

    const auto outputPaths = align_depth_sample::makeOutputPaths(options.outputDirectory);
    std::string outputError;
    if (!align_depth_sample::saveRegisteredDepthMap(textureDepthMap, outputPaths.registeredDepthMap,
                                                    outputError)) {
        std::cerr << outputError << std::endl;
        return 6;
    }
    std::cout << "Saved the registered depth map to file: " << outputPaths.registeredDepthMap
              << std::endl;

    if (!align_depth_sample::saveOrganizedTexturedPointCloud(
            texturedPointCloud, outputPaths.texturedPointCloud, outputError)) {
        std::cerr << outputError << std::endl;
        return 6;
    }
    std::cout << "Saved the organized depth-registered textured point cloud to file: "
              << outputPaths.texturedPointCloud << std::endl;

    return 0;
}
