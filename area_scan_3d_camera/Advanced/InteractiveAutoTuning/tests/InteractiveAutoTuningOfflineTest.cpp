// Compile this standalone test with the installed Mech-Eye SDK; it never connects to a camera.
#define MMIND_API_STATIC_LIBRARY
#define main interactiveAutoTuningSampleMain
#include "../InteractiveAutoTuning.cpp"
#undef main

#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>

namespace {

struct FakeUserSetParameter
{
    std::string name;
    mmind::eye::e_ParameterType type;
    int32_t integerValue{0};
    double floatingPointValue{0.0};
    bool booleanValue{false};
    std::string enumValue;
    std::vector<double> floatArrayValue;
    bool failValueRead{false};
};

struct FakeUserSet
{
    std::vector<FakeUserSetParameter> parameters;
    bool failEnumeration{false};
};

mmind::eye::stErrorStatus copyText(const std::string& text, char* buffer, size_t* bufferLength)
{
    if (!bufferLength)
        return mmind::eye::meErrorStatusMake(mmind::eye::MMIND_STATUS_INVALID_INPUT_ERROR,
                                            "missing length");
    const auto needed = text.size() + 1;
    if (buffer && *bufferLength < needed)
        return mmind::eye::meErrorStatusMake(mmind::eye::MMIND_STATUS_OUT_OF_RANGE_ERROR,
                                            "short buffer");
    if (buffer)
        std::memcpy(buffer, text.c_str(), needed);
    *bufferLength = needed;
    return mmind::eye::meErrorStatusMake(mmind::eye::MMIND_STATUS_SUCCESS, nullptr);
}

} // namespace

namespace mmind {
namespace eye {
extern "C" {

stErrorStatus meUserSetAddRef(USER_SET_HANDLE)
{
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meUserSetRelease(USER_SET_HANDLE)
{
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meUserSetGetAvailableParameterCount(const USER_SET_HANDLE handle, size_t* count)
{
    const auto* fixture = static_cast<const FakeUserSet*>(handle);
    if (fixture->failEnumeration)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "parameter enumeration failed");
    *count = fixture->parameters.size();
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meUserSetGetAvailableParameterName(const USER_SET_HANDLE handle, size_t index,
                                                 char* buffer, size_t* bufferLength)
{
    const auto* fixture = static_cast<const FakeUserSet*>(handle);
    return copyText(fixture->parameters.at(index).name, buffer, bufferLength);
}

stErrorStatus meUserSetGetParameterByName(const USER_SET_HANDLE handle, const char* name,
                                          PARAMETER_HANDLE* parameter)
{
    auto* fixture = static_cast<FakeUserSet*>(handle);
    for (auto& candidate : fixture->parameters) {
        if (candidate.name == name) {
            *parameter = &candidate;
            return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
        }
    }
    return meErrorStatusMake(MMIND_STATUS_PARAMETER_ERROR, "parameter not found");
}

stErrorStatus meParameterAddRef(PARAMETER_HANDLE)
{
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterRelease(PARAMETER_HANDLE)
{
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterGetType(const PARAMETER_HANDLE handle, e_ParameterType* type)
{
    *type = static_cast<const FakeUserSetParameter*>(handle)->type;
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterGetInt(const PARAMETER_HANDLE handle, int32_t* value)
{
    const auto* parameter = static_cast<const FakeUserSetParameter*>(handle);
    if (parameter->failValueRead)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "int read failed");
    *value = parameter->integerValue;
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterGetInt64(const PARAMETER_HANDLE, int64_t*)
{
    return meErrorStatusMake(MMIND_STATUS_NO_SUPPORT_ERROR,
                             "ZmqParameter does not support int64_t reads");
}

stErrorStatus meParameterGetDouble(const PARAMETER_HANDLE handle, double* value)
{
    const auto* parameter = static_cast<const FakeUserSetParameter*>(handle);
    if (parameter->failValueRead)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "float read failed");
    *value = parameter->floatingPointValue;
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterGetBool(const PARAMETER_HANDLE handle, int32_t* value)
{
    const auto* parameter = static_cast<const FakeUserSetParameter*>(handle);
    if (parameter->failValueRead)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "bool read failed");
    *value = parameter->booleanValue ? 1 : 0;
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

stErrorStatus meParameterGetEnumString(const PARAMETER_HANDLE handle, char* buffer,
                                       size_t* bufferLength)
{
    const auto* parameter = static_cast<const FakeUserSetParameter*>(handle);
    if (parameter->failValueRead)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "enum read failed");
    return copyText(parameter->enumValue, buffer, bufferLength);
}

stErrorStatus meParameterGetFloatArray(const PARAMETER_HANDLE handle, double* values,
                                       size_t capacity, size_t* count)
{
    const auto* parameter = static_cast<const FakeUserSetParameter*>(handle);
    if (parameter->failValueRead)
        return meErrorStatusMake(MMIND_STATUS_TIMEOUT_ERROR, "array read failed");
    *count = parameter->floatArrayValue.size();
    if (values) {
        if (capacity < *count)
            return meErrorStatusMake(MMIND_STATUS_OUT_OF_RANGE_ERROR, "short array");
        std::copy(parameter->floatArrayValue.begin(), parameter->floatArrayValue.end(), values);
    }
    return meErrorStatusMake(MMIND_STATUS_SUCCESS, nullptr);
}

} // extern "C"
} // namespace eye
} // namespace mmind

namespace {

int failures = 0;
int checks = 0;

void check(bool condition, const char* description)
{
    ++checks;
    if (!condition) {
        std::cerr << "FAIL: " << description << std::endl;
        ++failures;
    }
}

std::vector<unsigned char> readBytes(const std::string& path)
{
    std::ifstream stream(path, std::ios::binary);
    return std::vector<unsigned char>(std::istreambuf_iterator<char>(stream),
                                      std::istreambuf_iterator<char>());
}

void testRoiParsing()
{
    mmind::eye::ROI roi;
    check(parseRoiText("0,1,3,4", roi), "accepts four decimal coordinates");
    check(roi.upperLeftX == 0 && roi.upperLeftY == 1 && roi.width == 3 && roi.height == 4,
          "preserves the parsed coordinate order");

    const auto original = roi;
    for (const auto& invalid : {"", "1,2,3", "1,2,3,4,5", "1,,3,4", ",2,3,4",
                                "1,2,3,", " 1,2,3,4", "+1,2,3,4", "-1,2,3,4",
                                "1,2,3,4 ", "1,2,0,4", "1,2,3,0", "1,2,3x,4",
                                "0,0,18446744073709551616,1"}) {
        check(!parseRoiText(invalid, roi), "rejects malformed, zero, or overflowing ROI");
        check(roi.upperLeftX == original.upperLeftX && roi.upperLeftY == original.upperLeftY &&
                  roi.width == original.width && roi.height == original.height,
              "rejected ROI leaves output unchanged");
    }

    const auto maxUnsigned = std::to_string(std::numeric_limits<unsigned>::max());
    check(parseRoiText(maxUnsigned + ",0,1,1", roi), "accepts unsigned-coordinate limit");
    check(!parseRoiText(maxUnsigned + "0,0,1,1", roi),
          "rejects coordinates beyond this platform's unsigned limit");
    const auto maxSize = std::to_string(std::numeric_limits<size_t>::max());
    check(parseRoiText("0,0," + maxSize + ",1", roi), "accepts size_t extent limit");
    check(!parseRoiText("0,0," + maxSize + "0,1", roi),
          "rejects extents beyond this platform's size_t limit");
}

void testRoiBounds()
{
    const mmind::eye::Size frame(8, 6);
    check(roiFitsReference(mmind::eye::ROI(0, 0, 8, 6), frame),
          "accepts exact full-frame boundary");
    check(roiFitsReference(mmind::eye::ROI(7, 5, 1, 1), frame),
          "accepts final pixel boundary");
    check(!roiFitsReference(mmind::eye::ROI(8, 0, 1, 1), frame),
          "rejects left edge outside the image");
    check(!roiFitsReference(mmind::eye::ROI(0, 6, 1, 1), frame),
          "rejects top edge outside the image");
    check(!roiFitsReference(mmind::eye::ROI(7, 5, 2, 1), frame),
          "rejects width crossing the image boundary");
    check(!roiFitsReference(mmind::eye::ROI(7, 5, 1, 2), frame),
          "rejects height crossing the image boundary");
    check(!roiFitsReference(mmind::eye::ROI(0, 0, 0, 1), frame), "rejects zero width");
    check(!roiFitsReference(mmind::eye::ROI(0, 0, 1, 0), frame), "rejects zero height");
    check(!roiFitsReference(mmind::eye::ROI(0, 0, 1, 1), mmind::eye::Size()),
          "rejects empty captured reference");
    check(!roiFitsReference(mmind::eye::ROI(std::numeric_limits<unsigned>::max(), 0,
                                           std::numeric_limits<size_t>::max(), 1),
                            frame),
          "rejects extreme ROI without overflowing sums");

    const mmind::eye::ROI selectable(2, 1, 4, 3);
    check(roiFitsSelectable(mmind::eye::ROI(2, 1, 4, 3), selectable),
          "accepts the entire selectable rectangle");
    check(roiFitsSelectable(mmind::eye::ROI(5, 3, 1, 1), selectable),
          "accepts the selectable rectangle's last pixel");
    check(!roiFitsSelectable(mmind::eye::ROI(1, 1, 1, 1), selectable),
          "rejects ROI left of the selectable rectangle");
    check(!roiFitsSelectable(mmind::eye::ROI(2, 0, 1, 1), selectable),
          "rejects ROI above the selectable rectangle");
    check(!roiFitsSelectable(mmind::eye::ROI(5, 3, 2, 1), selectable),
          "rejects ROI crossing the selectable rectangle");
}

void testPortableImageFiles(const std::string& outputDirectory)
{
    mmind::eye::GrayScale2DImage grayscale;
    grayscale.resize(3, 2);
    for (size_t index = 0; index < 6; ++index)
        grayscale[index].gray = static_cast<uint8_t>(index + 1);
    const auto grayscalePath = outputDirectory + "/reference.pgm";
    check(savePortableGrayImage(grayscale, grayscalePath), "saves grayscale PGM");
    const auto grayscaleBytes = readBytes(grayscalePath);
    const std::string grayscaleHeader = "P5\n3 2\n255\n";
    const std::vector<unsigned char> expectedGray(grayscaleHeader.begin(), grayscaleHeader.end());
    const std::vector<unsigned char> grayPixels{1, 2, 3, 4, 5, 6};
    check(grayscaleBytes.size() == expectedGray.size() + 6 &&
              std::equal(expectedGray.begin(), expectedGray.end(), grayscaleBytes.begin()) &&
              std::equal(grayscaleBytes.begin() + expectedGray.size(), grayscaleBytes.end(),
                         grayPixels.begin()),
          "PGM header, dimensions, row stride, and pixels are exact");

    mmind::eye::Color2DImage color;
    color.resize(3, 2);
    color[0] = mmind::eye::ColorBGR{1, 2, 3};
    color[1] = mmind::eye::ColorBGR{4, 5, 6};
    color[2] = mmind::eye::ColorBGR{7, 8, 9};
    color[3] = mmind::eye::ColorBGR{10, 11, 12};
    color[4] = mmind::eye::ColorBGR{13, 14, 15};
    color[5] = mmind::eye::ColorBGR{16, 17, 18};
    const auto colorPath = outputDirectory + "/reference.ppm";
    check(savePortableColorImage(color, colorPath), "saves color PPM");
    const auto colorBytes = readBytes(colorPath);
    const std::string colorHeader = "P6\n3 2\n255\n";
    const std::vector<unsigned char> expectedColor(colorHeader.begin(), colorHeader.end());
    const std::vector<unsigned char> rgbPixels{3, 2, 1, 6, 5, 4, 9, 8, 7, 12, 11, 10,
                                               15, 14, 13, 18, 17, 16};
    check(colorBytes.size() == expectedColor.size() + 18 &&
              std::equal(expectedColor.begin(), expectedColor.end(), colorBytes.begin()) &&
              std::equal(colorBytes.begin() + expectedColor.size(), colorBytes.end(),
                         rgbPixels.begin()),
          "PPM header, row stride, and BGR-to-RGB conversion are exact");

    mmind::eye::GrayScale2DImage empty;
    const auto emptyPath = outputDirectory + "/empty.pgm";
    check(!savePortableGrayImage(empty, emptyPath) && !std::ifstream(emptyPath).good(),
          "rejects empty frame without creating a file");
    check(!savePortableGrayImage(grayscale, outputDirectory),
          "reports a path that cannot be opened for writing");
    check(!savePortableColorImage(color, outputDirectory),
          "reports a color path that cannot be opened for writing");
}

void testAppliedUserSetPrintsActualDynamicValues()
{
    using namespace mmind::eye;
    FakeUserSet fixture;
    fixture.parameters.push_back({"Scan3DExposureSequence", _FloatArray, 0, 0.0, false, "",
                                  {7.25, 12.5}});
    fixture.parameters.push_back({"Scan3DGain", _Int, 4});
    fixture.parameters.push_back({"Scan3DCodingMode", _Enum, 0, 0.0, false, "Fast"});
    fixture.parameters.push_back({"EnableDepthFilter", _Bool, 0, 0.0, true});
    UserSet userSet(&fixture);
    std::ostringstream output;
    const auto status = printAppliedUserSetParameters(userSet, "production", output);
    check(status.isOK(), "reads final values from current user set through public parameters");
    check(output.str() ==
              "Applied user set production (4 parameter values):\n"
              "  Scan3DExposureSequence = [7.25, 12.5]\n"
              "  Scan3DGain = 4\n"
              "  Scan3DCodingMode = Fast\n"
              "  EnableDepthFilter = true\n",
          "prints actual dynamic exposure, gain, coding, and bool values");

    fixture.parameters.resize(2);
    std::ostringstream smallerOutput;
    const auto smallerStatus = printAppliedUserSetParameters(userSet, "other-model", smallerOutput);
    check(smallerStatus.isOK() &&
              smallerOutput.str().find("Applied user set other-model (2 parameter values):") == 0 &&
              smallerOutput.str().find("Scan3DCodingMode") == std::string::npos,
          "uses the current model's enumerated count rather than a fixed parameter list");
}

void testAppliedUserSetReadFailureNeverPrintsPartialResult()
{
    using namespace mmind::eye;
    FakeUserSet fixture;
    fixture.parameters.push_back({"Scan3DExposureSequence", _FloatArray, 0, 0.0, false, "",
                                  {7.25, 12.5}});
    fixture.parameters.push_back({"Scan3DGain", _Int, 4});
    fixture.parameters.back().failValueRead = true;
    UserSet userSet(&fixture);
    std::ostringstream output;
    const auto status = printAppliedUserSetParameters(userSet, "production", output);
    check(status.errorCode == ErrorStatus::MMIND_STATUS_TIMEOUT_ERROR && output.str().empty(),
          "a failed parameter read cannot expose a partial or stale final group");

    fixture.failEnumeration = true;
    std::ostringstream enumerationOutput;
    const auto enumerationStatus =
        printAppliedUserSetParameters(userSet, "production", enumerationOutput);
    check(enumerationStatus.errorCode == ErrorStatus::MMIND_STATUS_TIMEOUT_ERROR &&
              enumerationOutput.str().empty(),
          "a failed parameter enumeration cannot report an applied value list");

    fixture.failEnumeration = false;
    fixture.parameters.clear();
    std::ostringstream emptyOutput;
    const auto emptyStatus = printAppliedUserSetParameters(userSet, "production", emptyOutput);
    check(emptyStatus.errorCode == ErrorStatus::MMIND_STATUS_NO_DATA_ERROR &&
              emptyOutput.str().empty(),
          "an empty applied user set is reported as missing data, not a complete parameter group");
}

} // namespace

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::cerr << "Usage: InteractiveAutoTuningOfflineTest <existing-temporary-directory>"
                  << std::endl;
        return 2;
    }
    testRoiParsing();
    testRoiBounds();
    testPortableImageFiles(argv[1]);
    testAppliedUserSetPrintsActualDynamicValues();
    testAppliedUserSetReadFailureNeverPrintsPartialResult();
    std::cout << "Offline sample checks: " << (failures == 0 ? "PASS" : "FAIL")
              << ", checks=" << checks << ", failures=" << failures << std::endl;
    return failures == 0 ? 0 : 1;
}
