/*******************************************************************************
 * BSD 3-Clause License
 *
 * Copyright (c) 2016-2026, Mech-Mind Robotics Technologies Co., Ltd.
 * All rights reserved.
 ******************************************************************************/

/*
With this sample, you can reproduce the complete three-step auto-tuning wizard of the Eye
Viewer through the interactive session API:

  Step 1: capture the dedicated reference image and choose an ROI on it.
  Step 2: generate the exposure-priority and speed-priority point-cloud previews.
  Step 3 (full auto tuning only): query the selected effect's dynamic parameter set, preview an
  edit from cached patterns, reset to the product preset, edit again, and print the canonical
  post-processing preview. The final apply uses the edited value when the selected preset has one.

Finally, the exact canonical preview token is applied and atomically persisted to the active user
set. The example then reads and prints its actual values through the public UserSet/Parameter API.

Auto tuning is unavailable while Partition Projection is active (Scan3DPartitionProjection is true).
Turn off Partition Projection and retry; getAutoTuningCapabilities() reports that reason.

Usage: InteractiveAutoTuning [--exposure-only]
       [--expected-ip=<address> --expected-serial=<serial>] [--roi=x,y,width,height]
The default run executes full auto tuning with the complete reference image as the ROI. It selects
surface quality when that effect is available, otherwise it uses the first post-processing effect
advertised by the connected camera. Passing --exposure-only executes only the first two steps and
keeps the coding-mode and post-processing parameters unchanged.
A real GUI client replaces the empty ROI with the rectangle drawn on reference.frame2D and
replaces the effect enums with the user's selections.
*/

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "area_scan_3d_camera/AutoTuning.h"
#include "area_scan_3d_camera/Camera.h"
#include "area_scan_3d_camera/api_util.h"

namespace {

template <typename T>
bool parseUnsignedDecimal(const std::string& text, size_t begin, size_t end, T& output)
{
    if (begin == end)
        return false;

    T value = 0;
    for (auto index = begin; index < end; ++index) {
        const auto character = text[index];
        if (character < '0' || character > '9')
            return false;
        const auto digit = static_cast<T>(character - '0');
        if (value > ((std::numeric_limits<T>::max)() - digit) / 10)
            return false;
        value = value * 10 + digit;
    }
    output = value;
    return true;
}

bool parseRoiText(const std::string& text, mmind::eye::ROI& output)
{
    const auto first = text.find(',');
    if (first == std::string::npos)
        return false;
    const auto second = text.find(',', first + 1);
    if (second == std::string::npos)
        return false;
    const auto third = text.find(',', second + 1);
    if (third == std::string::npos)
        return false;

    mmind::eye::ROI parsed;
    if (!parseUnsignedDecimal(text, 0, first, parsed.upperLeftX) ||
        !parseUnsignedDecimal(text, first + 1, second, parsed.upperLeftY) ||
        !parseUnsignedDecimal(text, second + 1, third, parsed.width) ||
        !parseUnsignedDecimal(text, third + 1, text.size(), parsed.height) || parsed.width == 0 ||
        parsed.height == 0)
        return false;

    output = parsed;
    return true;
}

bool roiFitsReference(const mmind::eye::ROI& roi, const mmind::eye::Size& referenceSize)
{
    const auto x = static_cast<size_t>(roi.upperLeftX);
    const auto y = static_cast<size_t>(roi.upperLeftY);
    return roi.width > 0 && roi.height > 0 && x < referenceSize.width &&
           y < referenceSize.height && roi.width <= referenceSize.width - x &&
           roi.height <= referenceSize.height - y;
}

bool roiFitsSelectable(const mmind::eye::ROI& roi, const mmind::eye::ROI& selectable)
{
    if (roi.width == 0 || roi.height == 0 || selectable.width == 0 ||
        selectable.height == 0 || roi.upperLeftX < selectable.upperLeftX ||
        roi.upperLeftY < selectable.upperLeftY)
        return false;

    const auto xOffset = static_cast<size_t>(roi.upperLeftX - selectable.upperLeftX);
    const auto yOffset = static_cast<size_t>(roi.upperLeftY - selectable.upperLeftY);
    return xOffset < selectable.width && yOffset < selectable.height &&
           roi.width <= selectable.width - xOffset &&
           roi.height <= selectable.height - yOffset;
}

bool savePortableGrayImage(const mmind::eye::GrayScale2DImage& image, const std::string& path)
{
    static_assert(sizeof(mmind::eye::Gray) == 1, "PGM requires one byte per grayscale pixel");
    if (image.isEmpty() || image.height() == 0 ||
        image.width() > static_cast<size_t>((std::numeric_limits<std::streamsize>::max)()) /
                            image.height())
        return false;

    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    if (!stream)
        return false;
    stream << "P5\n" << image.width() << ' ' << image.height() << "\n255\n";
    stream.write(reinterpret_cast<const char*>(image.data()),
                 static_cast<std::streamsize>(image.width() * image.height()));
    stream.close();
    return stream.good();
}

bool savePortableColorImage(const mmind::eye::Color2DImage& image, const std::string& path)
{
    if (image.isEmpty() || image.height() == 0 ||
        image.width() > static_cast<size_t>((std::numeric_limits<std::streamsize>::max)()) / 3 ||
        image.width() > (std::numeric_limits<size_t>::max)() / image.height())
        return false;

    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    if (!stream)
        return false;
    stream << "P6\n" << image.width() << ' ' << image.height() << "\n255\n";
    std::vector<char> rgbRow(image.width() * 3);
    for (size_t row = 0; row < image.height(); ++row) {
        for (size_t column = 0; column < image.width(); ++column) {
            const auto& pixel = image.data()[row * image.width() + column];
            rgbRow[column * 3] = static_cast<char>(pixel.r);
            rgbRow[column * 3 + 1] = static_cast<char>(pixel.g);
            rgbRow[column * 3 + 2] = static_cast<char>(pixel.b);
        }
        stream.write(rgbRow.data(), static_cast<std::streamsize>(rgbRow.size()));
        if (!stream)
            break;
    }
    stream.close();
    return stream.good();
}

bool saveReferenceImage(const mmind::eye::Frame2D& frame, std::string& outputPath)
{
    if (frame.isEmpty())
        return false;

    const auto referenceSize = frame.imageSize();
    switch (frame.colorType()) {
    case mmind::eye::ColorTypeOf2DCamera::Monochrome:
    {
        const auto image = frame.getGrayScaleImage();
        if (image.width() != referenceSize.width || image.height() != referenceSize.height)
            return false;
        outputPath = "AutoTuningReference.pgm";
        return savePortableGrayImage(image, outputPath);
    }
    case mmind::eye::ColorTypeOf2DCamera::Color:
    {
        const auto image = frame.getColorImage();
        if (image.width() != referenceSize.width || image.height() != referenceSize.height)
            return false;
        outputPath = "AutoTuningReference.ppm";
        return savePortableColorImage(image, outputPath);
    }
    case mmind::eye::ColorTypeOf2DCamera::Undefined:
        return false;
    }
    return false;
}

int fail(mmind::eye::Camera& camera, mmind::eye::AutoTuningSession& session,
         const mmind::eye::ErrorStatus& status)
{
    showError(status);
    if (session.isValid()) {
        // Preserve the primary error. Cancellation and close are best-effort cleanup here.
        (void)session.cancel();
        (void)session.close();
    }
    camera.disconnect();
    return -1;
}

std::string valueText(const mmind::eye::AutoTuningPostProcessParameter& parameter)
{
    using mmind::eye::AutoTuningParameterValueType;
    std::ostringstream stream;
    switch (parameter.valueType) {
    case AutoTuningParameterValueType::Integer:
    case AutoTuningParameterValueType::Enumeration:
        stream << parameter.integerValue;
        break;
    case AutoTuningParameterValueType::FloatingPoint:
        stream << parameter.floatingPointValue;
        break;
    case AutoTuningParameterValueType::Boolean:
        stream << (parameter.booleanValue ? "true" : "false");
        break;
    }
    return stream.str();
}

void printParameters(const std::string& heading,
                     const std::vector<mmind::eye::AutoTuningPostProcessParameter>& parameters)
{
    std::cout << heading << " (" << parameters.size() << " parameters):" << std::endl;
    for (const auto& parameter : parameters)
        std::cout << "  " << parameter.name << " = " << valueText(parameter)
                  << (parameter.unit.empty() ? "" : " " + parameter.unit) << std::endl;
}

mmind::eye::ErrorStatus readParameterValue(const mmind::eye::Parameter& parameter,
                                            std::string& text)
{
    using namespace mmind::eye;
    std::ostringstream value;
    value << std::setprecision(std::numeric_limits<double>::max_digits10);
    ErrorStatus status;
    switch (parameter.type()) {
    case Parameter::_Int:
    {
        const auto* typed = dynamic_cast<const IntParameter*>(&parameter);
        if (!typed)
            break;
        int number = 0;
        status = typed->getValue(number);
        value << number;
        break;
    }
    case Parameter::_Float:
    {
        const auto* typed = dynamic_cast<const FloatParameter*>(&parameter);
        if (!typed)
            break;
        double number = 0.0;
        status = typed->getValue(number);
        value << number;
        break;
    }
    case Parameter::_Bool:
    {
        const auto* typed = dynamic_cast<const BoolParameter*>(&parameter);
        if (!typed)
            break;
        bool enabled = false;
        status = typed->getValue(enabled);
        value << (enabled ? "true" : "false");
        break;
    }
    case Parameter::_Enum:
    {
        const auto* typed = dynamic_cast<const EnumParameter*>(&parameter);
        if (!typed)
            break;
        std::string name;
        status = typed->getValue(name);
        value << name;
        break;
    }
    case Parameter::_Roi:
    {
        const auto* typed = dynamic_cast<const RoiParameter*>(&parameter);
        if (!typed)
            break;
        ROI roi;
        status = typed->getValue(roi);
        value << '(' << roi.upperLeftX << ", " << roi.upperLeftY << ", " << roi.width << ", "
              << roi.height << ')';
        break;
    }
    case Parameter::_Range:
    {
        const auto* typed = dynamic_cast<const RangeParameter*>(&parameter);
        if (!typed)
            break;
        Range<int> range;
        status = typed->getValue(range);
        value << '[' << range.min << ", " << range.max << ']';
        break;
    }
    case Parameter::_FloatArray:
    {
        const auto* typed = dynamic_cast<const FloatArrayParameter*>(&parameter);
        if (!typed)
            break;
        std::vector<double> numbers;
        status = typed->getValue(numbers);
        value << '[';
        for (size_t index = 0; index < numbers.size(); ++index) {
            if (index > 0)
                value << ", ";
            value << numbers[index];
        }
        value << ']';
        break;
    }
    case Parameter::_RoiArray:
    {
        const auto* typed = dynamic_cast<const RoiArrayParameter*>(&parameter);
        if (!typed)
            break;
        std::vector<ROI> regions;
        status = typed->getValue(regions);
        value << '[';
        for (size_t index = 0; index < regions.size(); ++index) {
            if (index > 0)
                value << ", ";
            const auto& roi = regions[index];
            value << '(' << roi.upperLeftX << ", " << roi.upperLeftY << ", " << roi.width << ", "
                  << roi.height << ')';
        }
        value << ']';
        break;
    }
    case Parameter::_ProfileRoi:
    {
        const auto* typed = dynamic_cast<const ProfileRoiParameter*>(&parameter);
        if (!typed)
            break;
        ProfileROI roi;
        status = typed->getValue(roi);
        value << '(' << roi.xAxisCenter << ", " << roi.width << ", " << roi.height << ')';
        break;
    }
    case e_ParameterType::_String:
    {
        const auto* typed = dynamic_cast<const StringParameter*>(&parameter);
        if (!typed)
            break;
        std::string stringValue;
        status = typed->getValue(stringValue);
        value << std::quoted(stringValue);
        break;
    }
    case e_ParameterType::_Command:
    case e_ParameterType::_Category:
    case e_ParameterType::_Register:
        return {ErrorStatus::MMIND_STATUS_NO_SUPPORT_ERROR,
                "Command, category, and register nodes do not have printable scalar values."};
    }
    if (!status.isOK())
        return status;
    if (value.str().empty())
        return {ErrorStatus::MMIND_STATUS_PARAMETER_ERROR,
                "The public parameter type does not match its value accessor."};
    text = value.str();
    return {};
}

mmind::eye::ErrorStatus printAppliedUserSetParameters(const mmind::eye::UserSet& userSet,
                                                      const std::string& userSetName,
                                                      std::ostream& output)
{
    using namespace mmind::eye;
    std::vector<std::string> parameterNames;
    const auto namesStatus = userSet.getAvailableParameterNames(parameterNames);
    if (!namesStatus.isOK())
        return namesStatus;

    std::ostringstream values;
    size_t printedCount = 0;
    size_t nonValueCount = 0;
    for (const auto& name : parameterNames) {
        auto* parameter = userSet.getParameter(name);
        if (!parameter)
            return {ErrorStatus::MMIND_STATUS_PARAMETER_ERROR,
                    "Could not resolve the applied parameter " + name + '.'};
        const auto type = parameter->type();
        if (type == e_ParameterType::_Command || type == e_ParameterType::_Category ||
            type == e_ParameterType::_Register) {
            ++nonValueCount;
            continue;
        }

        std::string value;
        const auto valueStatus = readParameterValue(*parameter, value);
        if (!valueStatus.isOK()) {
            return {valueStatus.errorCode,
                    "Could not read applied parameter " + name + ": " +
                        valueStatus.errorDescription};
        }
        values << "  " << name << " = " << value << '\n';
        ++printedCount;
    }
    if (printedCount == 0)
        return {ErrorStatus::MMIND_STATUS_NO_DATA_ERROR,
                "The applied user set contains no readable parameter values."};

    output << "Applied user set " << userSetName << " (" << printedCount
           << " parameter values):\n" << values.str();
    if (nonValueCount != 0)
        output << "  (" << nonValueCount << " command/category/register nodes omitted)\n";
    return {};
}

bool editOneParameter(std::vector<mmind::eye::AutoTuningPostProcessParameter>& parameters)
{
    using mmind::eye::AutoTuningParameterValueType;
    for (auto& parameter : parameters) {
        switch (parameter.valueType) {
        case AutoTuningParameterValueType::Enumeration:
            for (const auto& entry : parameter.enumEntries) {
                if (entry.value != parameter.integerValue) {
                    parameter.integerValue = entry.value;
                    return true;
                }
            }
            break;
        case AutoTuningParameterValueType::Integer:
        {
            const auto increment = parameter.integerIncrement > 0 ? parameter.integerIncrement : 1;
            if (parameter.integerValue <= parameter.integerMaximum &&
                increment <= parameter.integerMaximum - parameter.integerValue) {
                parameter.integerValue += increment;
                return true;
            }
            if (parameter.integerValue >= parameter.integerMinimum &&
                increment <= parameter.integerValue - parameter.integerMinimum) {
                parameter.integerValue -= increment;
                return true;
            }
            break;
        }
        case AutoTuningParameterValueType::FloatingPoint:
        {
            const auto increment =
                parameter.floatingPointIncrement > 0.0 ? parameter.floatingPointIncrement : 0.0;
            if (increment > 0.0 &&
                parameter.floatingPointValue + increment <= parameter.floatingPointMaximum) {
                parameter.floatingPointValue += increment;
                return true;
            }
            if (increment > 0.0 &&
                parameter.floatingPointValue - increment >= parameter.floatingPointMinimum) {
                parameter.floatingPointValue -= increment;
                return true;
            }
            break;
        }
        case AutoTuningParameterValueType::Boolean:
            parameter.booleanValue = !parameter.booleanValue;
            return true;
        }
    }
    return false;
}

std::string effectFileStem(mmind::eye::AutoTuningPostProcessEffect effect)
{
    using mmind::eye::AutoTuningPostProcessEffect;
    switch (effect) {
    case AutoTuningPostProcessEffect::Completeness:
        return "Completeness";
    case AutoTuningPostProcessEffect::EdgeSharpness:
        return "EdgeSharpness";
    case AutoTuningPostProcessEffect::SurfaceQuality:
        return "SurfaceQuality";
    case AutoTuningPostProcessEffect::FlyingPointSuppression:
        return "FlyingPointSuppression";
    case AutoTuningPostProcessEffect::DetailPreservation:
        return "DetailPreservation";
    case AutoTuningPostProcessEffect::TransparentObject:
        return "TransparentObject";
    }
    return "PostProcess";
}

} // namespace

int main(int argc, char** argv)
{
    using namespace mmind::eye;

    bool exposureOnly = false;
    bool hasRequestedRoi = false;
    ROI requestedRoi;
    std::string expectedIp;
    std::string expectedSerial;
    const auto printUsage = [] {
        std::cerr << "Usage: InteractiveAutoTuning [--exposure-only] "
                     "[--expected-ip=<address> --expected-serial=<serial>] "
                     "[--roi=x,y,width,height]"
                  << std::endl;
    };
    for (int index = 1; index < argc; ++index) {
        const std::string argument(argv[index]);
        if (argument == "--exposure-only" && !exposureOnly) {
            exposureOnly = true;
        } else if (argument.rfind("--expected-ip=", 0) == 0 && expectedIp.empty()) {
            expectedIp = argument.substr(sizeof("--expected-ip=") - 1);
            if (expectedIp.empty()) {
                printUsage();
                return -1;
            }
        } else if (argument.rfind("--expected-serial=", 0) == 0 && expectedSerial.empty()) {
            expectedSerial = argument.substr(sizeof("--expected-serial=") - 1);
            if (expectedSerial.empty()) {
                printUsage();
                return -1;
            }
        } else if (argument.rfind("--roi=", 0) == 0 && !hasRequestedRoi) {
            if (!parseRoiText(argument.substr(sizeof("--roi=") - 1), requestedRoi)) {
                printUsage();
                return -1;
            }
            hasRequestedRoi = true;
        } else {
            printUsage();
            return -1;
        }
    }
    if (expectedIp.empty() != expectedSerial.empty()) {
        printUsage();
        return -1;
    }

    Camera camera;
    if (expectedIp.empty()) {
        if (!findAndConnect(camera))
            return -1;
    } else {
        const auto connectStatus = camera.connect(expectedIp);
        if (!connectStatus.isOK()) {
            showError(connectStatus);
            return -1;
        }
    }

    if (!expectedIp.empty()) {
        CameraInfo connectedInfo;
        const auto identityStatus = camera.getCameraInfo(connectedInfo);
        if (!identityStatus.isOK() || connectedInfo.ipAddress != expectedIp ||
            connectedInfo.serialNumber != expectedSerial) {
            if (!identityStatus.isOK())
                showError(identityStatus);
            else
                std::cerr << "The connected camera does not match the expected IP and serial "
                             "number; no auto-tuning operation was started."
                          << std::endl;
            camera.disconnect();
            return -1;
        }
    }

    AutoTuningCapabilities capabilities;
    auto status = camera.getAutoTuningCapabilities(capabilities);
    if (!status.isOK()) {
        showError(status);
        camera.disconnect();
        return -1;
    }
    const auto& requestedCapability =
        exposureOnly ? capabilities.autoExposureOnly : capabilities.fullAutoTuning;
    if (!requestedCapability.supported) {
        std::cerr << "The requested auto-tuning workflow is unavailable: "
                  << requestedCapability.description << std::endl;
        camera.disconnect();
        return -1;
    }
    if (!exposureOnly &&
        capabilities.protocolVersion < ME_AUTO_TUNING_POST_PROCESS_EX_MIN_PROTOCOL_VERSION) {
        std::cerr << "This sample's editable post-processing step requires interactive "
                     "auto-tuning protocol version 2 or later. Upgrade the camera firmware."
                  << std::endl;
        camera.disconnect();
        return -1;
    }
    if (!exposureOnly && capabilities.postProcessEffects.empty()) {
        std::cerr << "The camera advertises full auto tuning but no post-processing effect."
                  << std::endl;
        camera.disconnect();
        return -1;
    }

    AutoTuningSessionOptions options;
    options.workflow =
        exposureOnly ? AutoTuningWorkflow::AutoExposureOnly : AutoTuningWorkflow::FullAutoTuning;

    AutoTuningSession session;
    status = camera.createAutoTuningSession(options, session);
    if (!status.isOK()) {
        showError(status);
        camera.disconnect();
        return -1;
    }

    AutoTuningReference reference;
    status = session.captureReference(reference, 10000);
    if (!status.isOK())
        return fail(camera, session, status);

    const auto referenceSize = reference.frame2D.imageSize();
    std::cout << "Reference image: " << referenceSize.width << " x " << referenceSize.height
              << ", referenceId=" << reference.referenceId << std::endl;

    std::string referenceImagePath;
    if (!saveReferenceImage(reference.frame2D, referenceImagePath)) {
        std::cerr << "Could not save the captured reference image in the current directory."
                  << std::endl;
        (void)session.cancel();
        (void)session.close();
        camera.disconnect();
        return -1;
    }
    std::cout << "Reference image saved to " << referenceImagePath << std::endl;

    if (hasRequestedRoi &&
        (!roiFitsReference(requestedRoi, referenceSize) ||
         !roiFitsSelectable(requestedRoi, reference.selectableRoi))) {
        std::cerr << "The requested ROI is outside the captured reference image or its "
                     "selectable range ("
                  << referenceSize.width << " x " << referenceSize.height << ")." << std::endl;
        (void)session.cancel();
        (void)session.close();
        camera.disconnect();
        return -1;
    }

    // With no --roi option, the empty ROI selects the complete range. An explicit ROI uses
    // coordinates on this captured frame and retains its referenceId for preview generation.
    const ROI roi = hasRequestedRoi ? requestedRoi : ROI();

    AutoTuningExposurePreviews exposurePreviews;
    status = session.generateExposurePreviews(reference.referenceId, roi, exposurePreviews, 120000);
    if (!status.isOK())
        return fail(camera, session, status);

    std::cout << "Exposure preview planId=" << exposurePreviews.planId << std::endl;

    status = exposurePreviews.exposurePriority.saveUntexturedPointCloud(
        FileFormat::PLY, "ExposurePriority.ply", true);
    if (!status.isOK())
        return fail(camera, session, status);

    status = exposurePreviews.speedPriority.saveUntexturedPointCloud(FileFormat::PLY,
                                                                     "SpeedPriority.ply", true);
    if (!status.isOK())
        return fail(camera, session, status);

    AutoTuningSelection selection;
    selection.planId = exposurePreviews.planId;
    selection.exposureEffect = AutoTuningExposureEffect::ExposurePriority;
    selection.hasPostProcessEffect = !exposureOnly;
    if (!exposureOnly) {
        const auto preferred = std::find(capabilities.postProcessEffects.begin(),
                                         capabilities.postProcessEffects.end(),
                                         AutoTuningPostProcessEffect::SurfaceQuality);
        selection.postProcessEffect =
            preferred != capabilities.postProcessEffects.end()
                ? *preferred
                : capabilities.postProcessEffects.front();
    }
    const auto postProcessFileStem = effectFileStem(selection.postProcessEffect);

    AutoTuningPostProcessPreviewEx finalPostProcessPreview;
    if (!exposureOnly) {
        std::vector<AutoTuningPostProcessParameter> parameters;
        status = session.getPostProcessParameters(selection, parameters, 5000);
        if (!status.isOK())
            return fail(camera, session, status);
        printParameters("Selected product preset", parameters);

        AutoTuningPostProcessPreviewEx presetPreview;
        status = session.generatePostProcessPreviewEx(selection, parameters, presetPreview, 30000);
        if (!status.isOK())
            return fail(camera, session, status);
        printParameters("Canonical preset readback", presetPreview.canonicalParameters);

        status = presetPreview.frame3D.saveUntexturedPointCloud(
            FileFormat::PLY, postProcessFileStem + "PresetPreview.ply", true);
        if (!status.isOK())
            return fail(camera, session, status);

        const bool hasEditableAlternative = editOneParameter(parameters);
        if (hasEditableAlternative) {
            AutoTuningPostProcessPreviewEx editedPreview;
            status =
                session.generatePostProcessPreviewEx(selection, parameters, editedPreview, 30000);
            if (!status.isOK())
                return fail(camera, session, status);
            printParameters("Canonical edited readback", editedPreview.canonicalParameters);
            status = editedPreview.frame3D.saveUntexturedPointCloud(
                FileFormat::PLY, postProcessFileStem + "EditedPreview.ply", true);
            if (!status.isOK())
                return fail(camera, session, status);
        } else {
            std::cout << "The selected camera preset has no alternative editable value; "
                         "the edit demonstration was skipped."
                      << std::endl;
        }

        // Reset creates another validated preview of the current product preset. Because the
        // exposure candidate did not change, the service reprocesses the cached patterns.
        status = session.resetPostProcessPreview(selection, finalPostProcessPreview, 30000);
        if (!status.isOK())
            return fail(camera, session, status);
        printParameters("Canonical reset readback", finalPostProcessPreview.canonicalParameters);
        status = finalPostProcessPreview.frame3D.saveUntexturedPointCloud(
            FileFormat::PLY, postProcessFileStem + "ResetPreview.ply", true);
        if (!status.isOK())
            return fail(camera, session, status);

        if (hasEditableAlternative) {
            // The reset token is now stale. Preview the edited values again and apply only the
            // latest canonical readback, exercising the same path as a user edit after reset.
            status = session.generatePostProcessPreviewEx(selection, parameters,
                                                          finalPostProcessPreview, 30000);
            if (!status.isOK())
                return fail(camera, session, status);
            status = finalPostProcessPreview.frame3D.saveUntexturedPointCloud(
                FileFormat::PLY, postProcessFileStem + "FinalEditedPreview.ply", true);
            if (!status.isOK())
                return fail(camera, session, status);
        }
        printParameters("Final post-processing preview parameters",
                        finalPostProcessPreview.canonicalParameters);
    }

    AutoTuningApplyResult applyResult;
    status = exposureOnly
                 ? session.apply(selection, applyResult, 30000)
                 : session.applyEx(selection, finalPostProcessPreview.previewId,
                                    finalPostProcessPreview.previewRevision, applyResult, 30000);
    if (status.errorCode == ErrorStatus::MMIND_STATUS_LOCAL_PARAMETER_CACHE_STALE) {
        std::cerr << "Auto tuning was applied and persisted to user set: "
                  << applyResult.userSetName << " (applyId=" << applyResult.applyId
                  << ", fingerprint=" << applyResult.resultingConfigFingerprint << ").\n"
                  << "The local parameter cache could not be refreshed. Disconnect and "
                     "reconnect before reading parameters; do not repeat Apply.\n"
                  << status.errorDescription << std::endl;
        (void)session.close();
        camera.disconnect();
        return 2;
    }
    if (!status.isOK())
        return fail(camera, session, status);

    std::string currentUserSetName;
    status = camera.currentUserSet().getName(currentUserSetName);
    if (!status.isOK()) {
        std::cerr << "Auto tuning was applied and persisted to user set " << applyResult.userSetName
                  << ", but its name could not be read back. Reconnect to inspect parameters; "
                     "do not repeat Apply."
                  << std::endl;
        showError(status);
        (void)session.close();
        camera.disconnect();
        return 2;
    }
    if (currentUserSetName != applyResult.userSetName) {
        std::cerr << "Auto tuning was applied to user set " << applyResult.userSetName
                  << ", but the active user set is " << currentUserSetName
                  << ". Reconnect to inspect parameters; do not repeat Apply." << std::endl;
        (void)session.close();
        camera.disconnect();
        return 2;
    }

    status = printAppliedUserSetParameters(camera.currentUserSet(), currentUserSetName,
                                           std::cout);
    if (!status.isOK()) {
        std::cerr << "Auto tuning was applied and persisted to user set " << applyResult.userSetName
                  << ", but its final parameter values could not be read back. Reconnect to "
                     "inspect parameters; do not repeat Apply."
                  << std::endl;
        showError(status);
        (void)session.close();
        camera.disconnect();
        return 2;
    }

    status = camera.userSetManager().saveToFile("AutoTunedUserSets.json");
    if (!status.isOK()) {
        std::cerr << "Auto tuning was applied and persisted to user set " << applyResult.userSetName
                  << ", but the optional export of all user sets failed. Do not repeat Apply."
                  << std::endl;
        showError(status);
        (void)session.close();
        camera.disconnect();
        return 2;
    }

    std::cout << "Auto tuning succeeded and was persisted to user set: " << applyResult.userSetName
              << '\n'
              << "applyId=" << applyResult.applyId << ", planId=" << applyResult.planId << '\n'
              << "Result fingerprint: " << applyResult.resultingConfigFingerprint << std::endl;

    status = session.close();
    if (!status.isOK()) {
        showError(status);
        camera.disconnect();
        return -1;
    }
    camera.disconnect();
    return 0;
}
