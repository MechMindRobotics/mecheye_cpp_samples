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
With this sample, you can define and register the callback function for monitoring
line scanner events, including device disconnection and event payload changes.
*/

#include <chrono>
#include <ctime>
#include <atomic>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/LineScannerEvent.h"
#include "stereo_profiler/api_util.h"

namespace {

void printPayload(const mmind::eye::LineScannerEvent::Payload& payload)
{
    for (const auto& member : payload) {
        std::cout << "\t" << member.name << ": ";
        switch (member.type) {
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_UInt32:
            std::cout << member.value.uint32Value;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_Int32:
            std::cout << member.value.int32Value;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_Int64:
            std::cout << member.value.int64Value;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_Float:
            std::cout << member.value.floatValue;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_Double:
            std::cout << member.value.doubleValue;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_Bool:
            std::cout << std::boolalpha << member.value.boolValue;
            break;
        case mmind::eye::LineScannerEvent::PayloadMember::Type::_String:
            std::cout << member.value.stringValue;
            break;
        }
        std::cout << std::endl;
    }
}

} // namespace

int main()
{
    mmind::eye::LineScanner scanner;
    if (!findAndConnect(scanner))
        return -1;

    std::atomic_bool disconnected{false};

    auto callbackWithPUser = [](const mmind::eye::LineScannerEvent::EventData* eventDataPtr,
                                const void* extraPayload, void* pUser) {
        auto* context = static_cast<std::pair<mmind::eye::LineScanner*, std::atomic_bool*>*>(pUser);
        const auto occurMs = static_cast<std::chrono::milliseconds>(eventDataPtr->timestamp);
        std::time_t timeOccur = static_cast<std::time_t>(
            std::chrono::duration_cast<std::chrono::seconds>(occurMs).count());
        std::tm* tmOccur = std::localtime(&timeOccur);
        std::stringstream stream;
        stream << std::put_time(tmOccur, "%Y-%m-%d %X");

        std::cout << "A line scanner event has occurred." << std::endl
                  << "\tEvent ID:  " << eventDataPtr->eventId << std::endl
                  << "\tEvent Name: " << eventDataPtr->eventName << std::endl
                  << "\tTimestamp: " << stream.str() << "." << eventDataPtr->timestamp % 1000
                  << std::endl
                  << "\tFrame ID:  " << eventDataPtr->frameId << std::endl;

        if (eventDataPtr->eventId == 0x0001 && context && context->first) {
            context->second->store(true);
            context->first->disconnect();
        }
        if (!extraPayload)
            return;
        const auto& payload =
            *reinterpret_cast<const mmind::eye::LineScannerEvent::Payload*>(extraPayload);
        printPayload(payload);
    };

    auto callbackContext = std::make_pair(&scanner, &disconnected);

    const auto callback = std::bind(callbackWithPUser, std::placeholders::_1, std::placeholders::_2,
                                    &callbackContext);

    showError(scanner.setHeartbeatInterval(2000));

    std::vector<mmind::eye::LineScannerEvent::EventInfo> supportedEvents;
    const auto getEventsStatus =
        mmind::eye::LineScannerEvent::getSupportedEvents(scanner, supportedEvents);
    showError(getEventsStatus);
    if (!getEventsStatus.isOK()) {
        scanner.disconnect();
        return -1;
    }

    std::cout << "\nEvents supported by this line scanner\n";
    for (const auto& event : supportedEvents) {
        std::cout << "\n" << event.eventName << ": " << event.eventId << "\n";
        std::cout << "Register the callback function for the event " << event.eventName << ":\n";
        showError(mmind::eye::LineScannerEvent::registerLineScannerEventCallback(
            scanner, event.eventId, callback));
    }
    std::cout << std::endl;

    std::cout << "The program pauses for 20 seconds so you can trigger line scanner events."
              << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(20));

    if (!disconnected.load()) {
        for (const auto& event : supportedEvents) {
            std::cout << "Unregister the callback function for the event: " << event.eventName
                      << std::endl;
            showError(mmind::eye::LineScannerEvent::unregisterLineScannerEventCallback(
                scanner, event.eventId));
        }
        scanner.disconnect();
    }

    std::cout << "Disconnected from the line scanner successfully." << std::endl;
    return 0;
}
