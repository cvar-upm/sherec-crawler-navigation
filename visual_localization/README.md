<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# ArUco Detection
This ROS2 workspace is for the detection of the ArUco and everything needed to do that.

## Authors and development history

Both `hkkn_aruco_detection` and `hkkn_aruco_plugins` share the following authors:

- **Iván Clemente Alvarez del Río** — author of the original Python implementation,
  which served as the basis for the subsequent development.
- **Julián Camilo Giraldo Castro** — author of the C++ implementation and its
  integration with the Block Plugin Engine (BPE).

The current packages build on the original work and are distributed under the
BSD 3-Clause License. See the `LICENSE` file in each package.

## ROS2 packages
The following are a descriptions and contents of the packages:

### `hkkn_aruco_detection`

#### `calibrate` executable
This executable is in charge for calibration of a camera online or offline.
It's based on `hkkn_aruco3d_detection` package from [HKKNav ROS2 pkg](https://gitlab.com/cvar-upm/alpha/sherec/wp4/hkknav-ros2pkg).
The result of the calibration is a YAML file that has at least two properties: `camera_matrix` and `distortion_coefficients`.

Improvements over the previous work are:

- A better command arguments, thanks to OpenCV built-in feature, for changing properties and values when executing the program.
- The output file has more information, also information related to reproduce the calibration.
- If you have OpenCL installed and configured, you can enable it for OpenCV and get a better performance.
- There's a second phase calibration, optional, useful to get better results. This is configured by a threshold to discard frames with high RMS.
- You can choose if you want to apply some filters like gray-scale or gaussian. You can enable subpixel algorithm to get a better result on the calibration.
- It should be easier to extend it.

##### How to use it?
You must have a chessboard pattern printed.
You'll need the following features of your printed chessboard.

- Size of the squares
- Number of inner corners on vertical side (the same value is number of squares minus 1)
- Number of inner corners on horizontal side (the same value is number of squares minus 1)

With those values you can configure the values of the following arguments: `cb_size`, `cb_cols` and `cb_rows`.
So, for calibrating using a default camera and viewing the process should be the following command:
```bash
# NOTE: Remember to source the ROS2 workspace
ros2 run hkkn_aruco_detection calibrate --cb_size=0.02 --cb_cols=6 --cb_rows=4 --cb_draw --show
# There are some controls displayed
# You should show an output when detecting the chessboard

## NOTE:
# Add --use_ocl, if you have configured OpenCL
# Add --subpixel, if you want to perform that optimization
# Add --gray, if you want to add gray filter
# Add --extra, if you want more information on the output file
# Add --output=NAME, if you want the result file to be named NAME (default: calib.yaml)
# Add --cam=CAM_ID, if you want to change the camera to use
# Add --cam_*, to change other properties of the camera (Use --help to get more information)
```

With focus on the window, use the following controls (case sensitive):

- **SPACE/Left click**: Pause/Resume video or capturing
- **q/Q/ESC/Right click**: Quit recording/playing video, if you have capture frames, those are going to be processed
- **s/S**: Skip 30/60 frames
- **a/A**: Add frame for calibration

For an offline calibration to perform, you'll need to specify a video file using `--file` and with `--auto` to perform automatic calibration.
There are multiples video formats accept by OpenCV.
So, the following command should be:
```bash
# NOTE: Remember to source the ROS2 workspace
ros2 run hkkn_aruco_detection calibrate --cb_size=0.02 --cb_cols=6 --cb_rows=4 --file=recordings/chessboard.mp4 --auto
# Recommended to add: --delay=0 --fps=0

## NOTE: The other arguments can be used together
# Add --threshold=N, if you want to perform a second calibration discarding frames that produce a higher RMS than N (recommend: 0.5)
# Add --start_frame=N, if you want to skip the first N frames
# Add --buf=N, how much files to be added for calibration (default: 30)
# Add --save=DIR, if you want to save frames on directory DIR (no need to be created before)
# Add --delay=N, delay when saving a image in milliseconds (default: 200)
# Add --fps=N, trying to do frame rate at that speed (default: 60)
```

##### Command arguments
Here's the full list of arguments accepted.
The first column is the option and alias that you can use, those with one character must be specify with `-` (minus/dash), the rest must be done with `--` (double minus/dash).
To give a `VALUE` for an option must be done like this: `-f=VALUE` or `--file=VALUE`.
The second column is for the default value and the third one is for an explanation or description.
Values are type safe, for more information you could check [OpenCV CLParser](https://docs.opencv.org/5.0/main_modules/classcv_1_1CommandLineParser.html#detailed-description).
| Option | Default Value |  Description |
|--------|:-------------:|--------------|
| **General**
| help h usage ?   |          | Print this message |
| file f           |          | File to use instead of webcam |
| output o         |calib.yaml| Filename for output calibration |
| api              |0         | API backend, 0 for automatic detection |
| start_frame      |0         | Where to start or skip initial frames |
| fps              |60        | FPS to reproduce video file,<br>0 or negative values makes the video run as fast as posible |
| buf              |30        | Buffer size for storing images,<br>just for reserve memory ahead of time |
| delay            |200       | Delay when saving an image in milliseconds |
| threshold thresh |0.0       | Acceptance value of RMS when doing a second phase calibration,<br>0.0 or negative values means no second phase is executed |
| save             |          | Specify a directory where to save capture frames,<br>directory is created if not exists |
| save_ext         |png       | Photo extension when saving images |
| **ChessBoard**
| cb_cols          |7         | ChessBoard columns |
| cb_rows          |6         | ChessBoard rows |
| cb_size cb_sz    |0.034     | ChessBoard square size |
| cb_draw cb_show  |false     | Detected chessboard draw on image |
| cb_print         |false     | Print points of the detected chessboard |
| **Camera**
| cam              |0         | ID of the camera device |
| cam_width        |1280      | Request camera width |
| cam_height       |720       | Request camera height |
| cam_focus        |-1        | Request manual focus,<br>on -1 no configuration is perform,<br>on -2 force to be autofocus |
| cam_expo         |-1        | Request manual exposure,<br>on -1 no configuration is perform,<br>on -2 force to be autoexposure using 'cam_autoexpo' |
| cam_expo_off     |0.25      | Value use for turn off autoexposure,<br>it depends on the capture api backend used |
| cam_expo_on      |0.75      | Value use for turn on autoexposure,<br>it depends on the capture api backend used |
| **Miscellaneous**
| show             |false     | Show video/stream |
| auto             |false     | Adding frames for automatic calibration, no more frames than 'buf' |
| extra            |false     | Print extra information for calibration |
| subpixel         |false     | Refine sub-pixel accuracy |
| use_ocl          |false     | Use OpenCL to improve speed on processing |
| verbose          |false     | Print extra information |
| spin             |false     | Print spinner |
| gray             |false     | Apply a gray filter |
| gaussian         |false     | Apply a gaussian filter |
| gauss_power      |3         | When applying gaussian filter, how force should be used.<br>This number must be odd |

##### Calibration YAML
Here's an explanation about the values that can be found in `calib.yaml` output.
|            Key            | Description |
|---------------------------|-------------|
| source                    | Device or file use. Posible values: camera(0), file.mp4, rtsp://demo.example |
| source_width              | Width of the video capture |
| source_height             | Height of the video capture |
| source_api_backend        | Video I/O API used |
| cmd_args                  | Arguments passed to the program |
| cmd_all_args              | All arguments used by the program, most of them are default values |
| used_frames               | Number of frames used to make the calibration |
| rms                       | RMS of the calibration |
| camera_matrix             | Matrix of the camera with some properties |
| distortion_coefficients   | Distortion coefficients of the camera |
| std_dev_intrinsics        | Deviation of the calculated parameters, low values, close to 0, means that is good |
| std_dev_extrinsics        | Deviation of the calculated rotations and translations of every frame used |
| per_view_errors           | RMS from every frame |

More information:
- https://docs.opencv.org/5.0/py_tutorials/py_calib3d/py_calibration/py_calibration.html
- https://docs.opencv.org/4.13.0/d9/d0c/group__calib3d.html

## Useful tools
Here's a recopilation of good tools when trying to use cameras in Linux or other tools.

### OpenCL
To check if you have a OpenCL configure, because you installed graphics drivers of your graphics card.
Just use `clinfo`.
```bash
sudo apt install clinfo
clinfo | head -1
# Output: Number of platforms                               1
```
If you see a 0, then you must configure it.

For installing OpenCL things you should do the following:
```bash
sudo apt -y install opencl-headers ocl-icd-opencl-dev
```
Depending on the graphics card you have, you should install the vendor OpenCL ICD.
- NVIDIA: nvidia-opencl-icd
- Intel: intel-opencl-icd
- AMD: rocm-opencl
- General platform: mesa-opencl-icd

Related links:
[Here's more information](https://www.compilersutra.com/docs/gpu/opencl/basic/setting_up_opencl/),
[From a R tutorial](https://knygren.r-universe.dev/articles/opencltools/Chapter-01.html),
[AMD OpenCL](https://math.dartmouth.edu/~sarunas/amdgpu-opencl.html)

### GTK+ UVC Viewer
This is a software for capturing and viewing video from v4l2 devices.
You can test camera parameters with this software and visualize it.
```bash
sudo apt install guvcviewer
```

### Video4Linux
This a low level API for video capture, here you can install some tools to check resolution and characteristics of some webcams.
```bash
sudo apt install v4l-utils

# Show devices connected
v4l2-ctl --list-devices
## Posible output:
# C922 Pro Stream Webcam (usb-0000:00:14.0-1):
#         /dev/video2
#         /dev/video3
#         /dev/media1
# 
# Chicony USB2.0 Camera: Chicony  (usb-0000:00:14.0-7):
#         /dev/video0
#         /dev/video1
#         /dev/media0

# Show properties of the default camera
v4l2-ctl -l
# To check other cameras you should specify -d N
#  N should be the number for first /dev/videoN on the --list-devices
v4l2-ctl -l -d 2 # Check for C922 Pro Stream Webcam on the --list-devices output

# Show posible resolutions
v4l2-ctl --list-formats-ext # Add -d N, to change which camera information is shown
```

### Linux extandard tools
With `lsusb` you can get the resolutions and frecuencies for a camera, the output is more verbose.

First, find your camera: `lsusb`

Then, output all information: `sudo lsusb -s BUS:DEV -v # BUS and DEV are numbers from previous command`

When scrolling up to see the information retrieve, you should find something like this:
```txt
// Several of this things
      VideoStreaming Interface Descriptor:
        bLength                            54
        bDescriptorType                    36
        bDescriptorSubtype                  7 (FRAME_MJPEG)
        bFrameIndex                        17
        bmCapabilities                   0x00
          Still image unsupported
        wWidth                           1920
        wHeight                          1080
        dwMinBitRate                165888000
        dwMaxBitRate                995328000
        dwMaxVideoFrameBufferSize     4147200
        dwDefaultFrameInterval         333333
        bFrameIntervalType                  7
        dwFrameInterval( 0)            333333
        dwFrameInterval( 1)            416666
        dwFrameInterval( 2)            500000
        dwFrameInterval( 3)            666666
        dwFrameInterval( 4)           1000000
        dwFrameInterval( 5)           1333333
        dwFrameInterval( 6)           2000000
```

Important values are:

- `wWidth`: As the name suggest, width of the resolution
- `wHeight`: As the name suggest, height of the resolution
- `dwFrameInterval`: The frecuency/interval that can work, these values are in 100ns (**ms**: dwFrameInterval/10000, **hz**: 10000000/dwFrameInterval)
