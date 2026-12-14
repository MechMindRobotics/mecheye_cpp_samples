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
With this sample, you can connect to a line scanner.
*/

#include <regex>
#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/api_util.h"

int main()
{
    std::cout << "Discovering all available line scanners..." << std::endl;
    std::vector<mmind::eye::LineScannerInfo> scannerInfoList =
        mmind::eye::LineScanner::discoverLineScanners();

    if (scannerInfoList.empty()) {
        std::cout << "No line scanners found." << std::endl;
        return -1;
    }

    // Display the information of all available line scanners.
    for (int i = 0; i < scannerInfoList.size(); i++) {
        std::cout << "Line scanner index: " << i << std::endl;
        printLineScannerInfo(scannerInfoList[i]);
    }

    std::cout << "Please enter the index of the line scanner that you want to connect: ";
    unsigned inputIndex;

    // Enter the index of the line scanner to be connected and check if the index is valid.
    while (1) {
        std::string str;
        std::cin >> str;
        if (std::regex_match(str.begin(), str.end(), std::regex{"[0-9]+"}) &&
            atoi(str.c_str()) < scannerInfoList.size()) {
            inputIndex = atoi(str.c_str());
            break;
        }
        std::cout << "Input invalid! Please enter the index of the line scanner that you want to "
                     "connect: ";
    }

    mmind::eye::LineScanner scanner;
    const std::string successMessage = "Connected to the line scanner successfully.";
    showError(scanner.connect(scannerInfoList[inputIndex]), successMessage);

    scanner.disconnect();
    std::cout << "Disconnected from the line scanner successfully." << std::endl;
    return 0;
}
