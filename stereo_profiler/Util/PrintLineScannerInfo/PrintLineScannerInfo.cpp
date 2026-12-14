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
With this sample, you can obtain and print the line scanner information, such as model, serial
number, firmware version, and temperatures.
*/

#include "stereo_profiler/LineScanner.h"
#include "stereo_profiler/api_util.h"

int main()
{
    mmind::eye::LineScanner scanner;
    if (!findAndConnect(scanner))
        return -1;

    mmind::eye::LineScannerInfo scannerInfo;
    showError(scanner.getLineScannerInfo(scannerInfo));
    printLineScannerInfo(scannerInfo);

    mmind::eye::LineScannerTemperature temperature;
    showError(scanner.getTemperature(temperature));
    std::cout << ".....Line scanner temperatures....." << std::endl;
    std::cout << std::fixed << std::setprecision(1);
    std::cout << "FPGA:           " << temperature.fpgaTemperature << " C" << std::endl;
    std::cout << "Left camera:    " << temperature.leftCameraTemperature << " C" << std::endl;
    std::cout << "Right camera:   " << temperature.rightCameraTemperature << " C" << std::endl;
    std::cout << "Color camera:   " << temperature.colorCameraTemperature << " C" << std::endl;
    std::cout << "Laser:          " << temperature.laserTemperature << " C" << std::endl;
    std::cout << "...................................." << std::endl;
    std::cout << std::defaultfloat << std::setprecision(6);
    std::cout << std::endl;

    scanner.disconnect();
    std::cout << "Disconnected from the line scanner successfully." << std::endl;
    return 0;
}
