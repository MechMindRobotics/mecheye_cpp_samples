/*
With this sample, you can set a writable root directory for Mech-Eye API logs, obtain the
effective log directory, export the generated logs, and query the log persistence status.
*/

#include <iostream>
#include <string>

#ifdef _WIN32
#include <windows.h>
#endif

#include "Log.h"

namespace {

void printError(const std::string& operation, const mmind::eye::ErrorStatus& status)
{
    std::cerr << operation << " failed. Error code: " << static_cast<int>(status.errorCode)
              << ", description: " << status.errorDescription << std::endl;
}

std::string joinedPath(const std::string& root, const std::string& child)
{
    if (root.empty())
        return child;
    const auto lastCharacter = root.back();
    return root + (lastCharacter == '/' || lastCharacter == '\\' ? "" : "/") + child;
}

#ifdef _WIN32
std::string wideStringToUtf8(const wchar_t* value)
{
    if (!value)
        return {};

    const auto size =
        WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, value, -1, nullptr, 0, nullptr, nullptr);
    if (size <= 0)
        return {};

    std::string utf8(static_cast<std::size_t>(size), '\0');
    if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, value, -1, &utf8[0], size, nullptr,
                            nullptr) != size)
        return {};
    utf8.pop_back();
    return utf8;
}
#endif

int run(const std::string& requestedRuntimeDataRoot)
{
    if (requestedRuntimeDataRoot.find_first_not_of(" \t\r\n") == std::string::npos) {
        std::cerr << "The runtime data root cannot be empty." << std::endl;
        return 1;
    }

    // Set the runtime data root before any other API call that may initialize the Logger.
    const auto setStatus = mmind::eye::setRuntimeDataRoot(requestedRuntimeDataRoot);
    if (!setStatus.isOK()) {
        printError("Setting the runtime data root", setStatus);
        return 1;
    }

    std::string runtimeDataRoot;
    const auto rootStatus = mmind::eye::runtimeDataRoot(runtimeDataRoot);
    if (!rootStatus.isOK()) {
        printError("Querying the injected runtime data root", rootStatus);
        return 1;
    }

    std::string logDirectory;
    const auto directoryStatus = mmind::eye::currentApiLogDir(logDirectory);
    if (!directoryStatus.isOK()) {
        printError("Resolving the API log directory", directoryStatus);
        return 1;
    }

    // exportLogs() initializes the Logger and creates a real API log file without requiring a
    // camera. The exported copy makes this sample suitable for a standalone smoke test.
    const auto exportDirectory = joinedPath(runtimeDataRoot, "exported_api_logs");
    const auto exportStatus = mmind::eye::exportLogs(exportDirectory, true);
    if (!exportStatus.isOK()) {
        printError("Exporting the API logs", exportStatus);
        return 1;
    }

    mmind::eye::LogStatus logStatus;
    const auto queryStatus = mmind::eye::getLogStatus(logStatus);
    if (!queryStatus.isOK()) {
        printError("Querying the API log persistence status", queryStatus);
        return 1;
    }

    std::cout << "Injected runtime data root: " << runtimeDataRoot << '\n'
              << "API log directory: " << logDirectory << '\n'
              << "Exported logs: " << exportDirectory << '\n'
              << "Log persistence state: " << static_cast<int>(logStatus.state) << '\n'
              << "Log persistence code: " << static_cast<int>(logStatus.code) << '\n'
              << "Dropped log events: " << logStatus.dropEventCount << std::endl;

    if (logStatus.state != mmind::eye::LogPersistState::Healthy) {
        std::cerr << "Log persistence is not healthy: " << logStatus.message << std::endl;
        return 2;
    }

    return 0;
}

} // namespace

#ifdef _WIN32
int wmain(int argc, wchar_t* argv[])
#else
int main(int argc, char* argv[])
#endif
{
    if (argc != 2) {
        std::cerr << "Usage: ConfigureApiLogging <runtime-data-root>" << std::endl;
        return 1;
    }

#ifdef _WIN32
    return run(wideStringToUtf8(argv[1]));
#else
    return run(argv[1]);
#endif
}
