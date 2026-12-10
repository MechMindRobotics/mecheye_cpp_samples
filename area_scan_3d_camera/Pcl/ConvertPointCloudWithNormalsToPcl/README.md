# ConvertPointCloudWithNormalsToPcl Sample

With this sample, you can obtain the point cloud data with normals from the camera and convert it to the PCL data structure.

The sample requires the PCL `common` and `io` components for point cloud conversion and PLY output. If the PCL `visualization` component is available in the user's build environment, the sample also displays the converted point clouds with PCLVisualizer. If it is unavailable, the sample still builds and saves the PLY files for viewing with an external PLY viewer.

If you have any questions or have anything to share, feel free to post on the [Mech-Mind Online Community](https://community.mech-mind.com/). The community also contains a [specific category for development with Mech-Eye SDK](https://community.mech-mind.com/c/mech-eye-sdk-development/19).

## Build the Sample

Prerequisites and instructions for building the sample on Windows and Ubuntu are provided.

### Windows

#### Prerequisites

The following software are required to build this sample. Please download and install these software.

* [Mech-Eye SDK (latest version)](https://downloads.mech-mind.com/?tab=tab-sdk)
* [Visual Studio (version 2017 or above)](https://visualstudio.microsoft.com/vs/community/)
* [CMake (version 3.2 or above)](https://cmake.org/download/)
* [PCL (version 1.8.1 or above)](https://github.com/PointCloudLibrary/pcl/releases): Refer to the following table and determine the version of PCL to install based on the version of Visual Studio. Download the EXE installer from the **Assets** section of the version that you want to install.

   | Visual Studio version | Supported PCL versions |
   | :-------------------- | :--------------------- |
   | 2017                  | 1.8.1–1.9.1            |
   | 2019                  | 1.8.1–1.12.1           |
   | 2022                  | 1.8.1 and above        |

  > Note: PCL is not supported in Visual Studio 2017.

#### Instructions

1. Make sure that the sample is stored in a location with read and write permissions.
2. Add the following directories to the **Path** environment variable:

   * `C:\Program Files\OpenNI\Tools`

3. Run Cmake and set the source and build paths:
  
   | Field                       | Path                                        |
   | :-------------------------- | :------------------------------------------ |
   | Where is the source code    | xxx/ConvertPointCloudWithNormalsToPcl       |
   | Where to build the binaries | xxx/ConvertPointCloudWithNormalsToPcl/build |

4. Click the **Configure** button. In the pop-up window, set the generator and platform according to the actual situation, and then click the **Finish** button.
5. When the log displays **Configuring done**, click the **Generate** button. When the log displays **Generating done**, click the **Open Project** button.
6. In Visual Studio toolbar, change the solution configuration from **Debug** to **Release**.
7. In the **Solution Explorer** panel, right-click the sample, and select **Set as Startup Project**.
8. Click the **Local Windows Debugger** button in the toolbar to run the sample.
9. Enter the index of the camera to which you want to connect, and press the Enter key. The obtained files are saved to the `build` folder.

### Ubuntu

Ubuntu 18 or above is required.

#### Prerequisites

* Update the software source list.
  
  ```bash
  sudo apt-get update
  ```

* Install required tools.
  
  ```bash
  sudo apt-get install -y build-essential pkg-config cmake
  ```

* Install [Mech-Eye SDK (latest version)](https://downloads.mech-mind.com/?tab=tab-sdk).

  >Note: If you have installed Mech-Eye SDK before, please uninstall it first with the following command:
  >
  >```bash
  >sudo dpkg -P MechEyeApi
  >```
  
  * If the system architecture is AMD64, execute the following command:

    ```bash
    sudo dpkg -i 'Mech-Eye_API_x.x.x_amd64.deb'
    ```

  * If the system architecture is ARM64, execute the following command:

    ```bash
    sudo dpkg -i 'Mech-Eye_API_x.x.x_arm64.deb'
    ```

  * Install third-party libraries: PCL is required.

    * Install PCL:

      ```bash
      sudo apt-get install libpcl-dev
      ```

    > Note: On different versions of Ubuntu, this command installs different versions of PCL. On Ubuntu 18.04, PCL 1.8.1 is installed; on Ubuntu 20.04, PCL 1.10.0 is installed.

#### Instructions

1. Navigate to the directory of the sample.

   ```bash
   cd xxx/area_scan_3d_camera/Pcl/ConvertPointCloudWithNormalsToPcl/
   ```

2. Configure and build the sample.

   ```bash
   sudo mkdir build && cd build
   sudo cmake ..
   sudo make
   ```

3. Run the sample.

   ```bash
   sudo ./ConvertPointCloudWithNormalsToPcl
   ```

4. Enter the index of the camera to which you want to connect, and press the Enter key. The obtained files are saved to `/ConvertPointCloudWithNormalsToPcl/build`.
