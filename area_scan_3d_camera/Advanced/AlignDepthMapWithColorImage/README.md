# AlignDepthMapWithColorImage Sample

With this sample, you can register a depth map to the texture image plane for cameras that use a separate 2D camera for texturing (such as Mech-Eye LSR L, LSR XL, LSR S, DEEP, and ULTRA M), and then generate a textured point cloud organized by texture pixels.

The sample reports the depth-registration time, textured-point-cloud generation time, and end-to-end time. It saves the following files in the selected output directory:

* `RegisteredDepthMap.tiff`: a single-channel 32-bit floating-point depth map at the texture-image resolution.
* `DepthRegisteredTexturedPointCloud.ply`: an organized ASCII PLY with one vertex for every texture pixel.

The registered depth map has the same resolution as the texture image. Each valid value is `Zc`, the Z coordinate in the texture camera reference frame; it is not the original depth-camera `Zd`. Unmapped pixels contain NaN. The generated point cloud is organized in texture-pixel row-major order, while XYZ is expressed in the depth camera reference frame. Invalid points remain in the PLY as NaN XYZ with the color of the corresponding texture pixel and alpha 255.

Run the sample without arguments to discover cameras and select one interactively:

```text
AlignDepthMapWithColorImage.exe
```

For automated use, provide the camera IP and an existing output directory explicitly:

```text
AlignDepthMapWithColorImage.exe --device-ip <camera-ip> --output-dir <existing-directory> --non-interactive
```

When `--device-ip` is specified, the sample connects directly to that address and does not fall back to camera discovery or an index. The sample does not create the output directory. Run `AlignDepthMapWithColorImage.exe --help` to see all options without discovering cameras.

If you have any questions or have anything to share, feel free to post on the [Mech-Mind Online Community](https://community.mech-mind.com/). The community also contains a [specific category for development with Mech-Eye SDK](https://community.mech-mind.com/c/mech-eye-sdk-development/19).

## Build the Sample

Prerequisites and instructions for building the sample on Windows and Ubuntu are provided.

### Windows

#### Prerequisites

The following software are required to build this sample. Please download and install these software.

* [Mech-Eye SDK (latest version)](https://downloads.mech-mind.com/?tab=tab-sdk)
* [Visual Studio (version 2017 or above)](https://visualstudio.microsoft.com/vs/community/)
* [CMake (version 3.19 or above)](https://cmake.org/download/)
* [OpenCV](https://opencv.org/releases/)

#### Instructions

1. Make sure that the sample is stored in a location with read and write permissions.
2. Run Cmake and set the source and build paths:

   | Field                       | Path                                |
   | :----                       | :----                               |
   | Where is the source code    | xxx/AlignDepthMapWithColorImage     |
   | Where to build the binaries | xxx/AlignDepthMapWithColorImage/build |

3. Click the **Configure** button. In the pop-up window, set the generator and platform according to the actual situation, and then click the **Finish** button.
4. When the log displays **Configuring done**, click the **Generate** button. When the log displays **Generating done**, click the **Open Project** button.
5. In Visual Studio toolbar, change the solution configuration from **Debug** to **Release**.
6. In the **Solution Explorer** panel, right-click the sample, and select **Set as Startup Project**.
7. Click the **Local Windows Debugger** button in the toolbar to run the sample.
8. Run the sample without arguments and enter the camera index, or provide the automated options shown above. Without `--output-dir`, the obtained files are saved to the working directory.

### Ubuntu

Ubuntu 18 or above is required.

#### Prerequisites

* Update the software source list.

  ```bash
  sudo apt-get update
  ```

* Install required tools.

  ```bash
  sudo apt-get install -y build-essential pkg-config cmake libopencv-dev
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

#### Instructions

1. Navigate to the directory of the sample.

   ```bash
   cd xxx/area_scan_3d_camera/Advanced/AlignDepthMapWithColorImage/
   ```

2. Configure and build the sample.

   ```bash
   sudo mkdir build && cd build
   sudo cmake ..
   sudo make
   ```

3. Run the sample.

   ```bash
   sudo ./AlignDepthMapWithColorImage
   ```

   To connect directly without an interactive prompt, provide an explicit IP and an existing output directory:

   ```bash
   sudo ./AlignDepthMapWithColorImage --device-ip <camera-ip> \
       --output-dir <existing-directory> --non-interactive
   ```

4. Without automated options, enter the index of the camera to which you want to connect. Without `--output-dir`, the obtained files are saved to the working directory.
