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

#include "sample_options.h"

#include <sstream>

namespace align_depth_sample {

namespace {

bool hasValue(const std::vector<std::string>& arguments, const std::size_t optionIndex)
{
    const std::size_t valueIndex = optionIndex + 1;
    return valueIndex < arguments.size() && !arguments[valueIndex].empty() &&
           arguments[valueIndex].compare(0, 2, "--") != 0;
}

ParseResult argumentError(const std::string& message, std::string& errorMessage)
{
    errorMessage = message;
    return ParseResult::Error;
}

} // namespace

ParseResult parseSampleOptions(const std::vector<std::string>& arguments, SampleOptions& options,
                               std::string& errorMessage)
{
    options = SampleOptions{};
    errorMessage.clear();

    bool deviceIpSeen = false;
    bool outputDirectorySeen = false;
    bool nonInteractiveSeen = false;
    bool helpSeen = false;

    for (std::size_t index = 0; index < arguments.size(); ++index) {
        const std::string& argument = arguments[index];
        if (argument == "--help") {
            if (helpSeen)
                return argumentError("Duplicate option: --help", errorMessage);
            helpSeen = true;
            continue;
        }

        if (argument == "--device-ip") {
            if (deviceIpSeen)
                return argumentError("Duplicate option: --device-ip", errorMessage);
            if (!hasValue(arguments, index))
                return argumentError("Missing value for --device-ip", errorMessage);
            options.deviceIp = arguments[++index];
            deviceIpSeen = true;
            continue;
        }

        if (argument == "--output-dir") {
            if (outputDirectorySeen)
                return argumentError("Duplicate option: --output-dir", errorMessage);
            if (!hasValue(arguments, index))
                return argumentError("Missing value for --output-dir", errorMessage);
            options.outputDirectory = arguments[++index];
            outputDirectorySeen = true;
            continue;
        }

        if (argument == "--non-interactive") {
            if (nonInteractiveSeen)
                return argumentError("Duplicate option: --non-interactive", errorMessage);
            options.nonInteractive = true;
            nonInteractiveSeen = true;
            continue;
        }

        return argumentError("Unknown option: " + argument, errorMessage);
    }

    if (helpSeen)
        return ParseResult::Help;

    if (options.nonInteractive && options.deviceIp.empty())
        return argumentError("--non-interactive requires --device-ip", errorMessage);

    return ParseResult::Success;
}

std::string sampleUsage()
{
    std::ostringstream stream;
    stream << "Usage:\n"
           << "  AlignDepthMapWithColorImage.exe\n"
           << "  AlignDepthMapWithColorImage.exe --device-ip <ip-address> "
              "[--output-dir <existing-directory>] [--non-interactive]\n"
           << "  AlignDepthMapWithColorImage.exe --help\n\n"
           << "Options:\n"
           << "  --device-ip <ip-address>          Connect directly to this IP address without "
              "device discovery fallback.\n"
           << "  --output-dir <existing-directory> Save output files to this existing directory; "
              "the default is the current directory.\n"
           << "  --non-interactive                 Skip the capture confirmation; requires "
              "--device-ip.\n"
           << "  --help                            Print this help and exit without discovering "
              "cameras.\n";
    return stream.str();
}

} // namespace align_depth_sample
