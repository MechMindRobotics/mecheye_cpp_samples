/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2016-2026, Mech-Mind Robotics Technologies Co., Ltd.
 * All rights reserved.
 ******************************************************************************/

/*
With this sample, you can run full auto tuning or exposure-only tuning and then capture a 3D frame.
Auto tuning is unavailable while Partition Projection is active (Scan3DPartitionProjection is true).
Turn off Partition Projection and retry.
*/

#include <iostream>
#include <string>

#include "area_scan_3d_camera/Camera.h"
#include "area_scan_3d_camera/api_util.h"

int main(int argc, char* argv[])
{
    bool exposureOnly = false;
    if (argc > 1) {
        if (argc != 2 || std::string(argv[1]) != "--exposure-only") {
            std::cout << "Usage: AutoTuning [--exposure-only]" << std::endl;
            return -1;
        }
        exposureOnly = true;
    }

    mmind::eye::Camera camera;
    if (!findAndConnect(camera))
        return -1;

    mmind::eye::AutoTuningOptions options;
    options.workflow = exposureOnly ? mmind::eye::AutoTuningWorkflow::AutoExposureOnly
                                    : mmind::eye::AutoTuningWorkflow::FullAutoTuning;
    // An empty ROI means the full image. To tune a smaller area, set for example:
    // options.roi = mmind::eye::ROI(200, 150, 800, 600);
    options.exposureEffect = mmind::eye::AutoTuningExposureEffect::ExposurePriority;
    // This option is applied only by the full auto-tuning workflow.
    options.postProcessEffect = mmind::eye::AutoTuningPostProcessEffect::Completeness;

    const auto status = camera.runAutoTuning(options, 120000);
    if (!status.isOK()) {
        showError(status);
        camera.disconnect();
        return -1;
    }

    if (exposureOnly) {
        std::cout << "Auto exposure succeeded and preserved the coding-mode and post-processing "
                     "parameters."
                  << std::endl;
    } else {
        std::cout << "Auto tuning succeeded and applied the selected exposure, coding-mode, and "
                     "post-processing parameters."
                  << std::endl;
    }

    std::string currentUserSetName;
    const auto getNameStatus = camera.currentUserSet().getName(currentUserSetName);
    if (!getNameStatus.isOK()) {
        showError(getNameStatus);
        camera.disconnect();
        return -1;
    }

    const std::string exportFileName{"AutoTunedUserSets.json"};
    const auto exportStatus = camera.userSetManager().saveToFile(exportFileName);
    if (!exportStatus.isOK()) {
        showError(exportStatus);
        camera.disconnect();
        return -1;
    }

    std::cout << "The auto-tuned result is stored in the active user set (parameter group): "
              << currentUserSetName << std::endl;
    std::cout << "Exported all user sets to \"" << exportFileName
              << "\". Read user set \"" << currentUserSetName
              << "\" in that file for the auto-tuned parameters." << std::endl;

    mmind::eye::Frame3D frame3D;
    const auto captureStatus = camera.capture3D(frame3D, 10000);
    if (!captureStatus.isOK()) {
        showError(captureStatus);
        camera.disconnect();
        return -1;
    }

    std::cout << "Captured a 3D frame using the auto-tuned parameters." << std::endl;
    camera.disconnect();
    return 0;
}
