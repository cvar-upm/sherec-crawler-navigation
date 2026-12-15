// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include <opencv2/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/core/ocl.hpp>
#include <filesystem>
#include <iterator>
#include <iostream>
#include <sstream>
#include <chrono>
#include <thread>

using cv::Mat;
using cv::UMat;
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;

extern const std::vector<std::string> keys_full_args;
extern const std::string parser_keys;
inline std::vector<cv::Point3f> create_chessboard(int, int, double);
const std::string win_name{"Camera calibration"};
// TODO: Add more things inside App class instead of having referencies
// TODO: Visualization part should be go on other thread
// TODO: OpenCL better to autodetected as OpenCV do as normally, instead of force ON/OFF
class App
{
public:
    enum class State
    {
        RUNNING,
        EXIT,
        PAUSE
    };
    App(cv::VideoCapture &, std::uint64_t &, UMat &, const std::vector<cv::Point3f> &, const std::vector<cv::Point2f> &, cv::CommandLineParser &, int, char **, unsigned, unsigned);
    bool read(cv::UMat &image);
    bool findChessboardCornersSB(cv::InputArray image, cv::Size patternSize, cv::OutputArray corners, int flags = 0);
    void skip_frames(std::uint64_t);
    void spinner();
    void print_controls();
    void handle_key_event();
    bool read_next_frame();
    void save_for_calibration();
    void check_save_for_calibration();
    void calibrate(bool extra, int flags = 0);
    void calibrate_2nd(bool extra, int flags = 0);
    void set_state(State value) { state_ = value; }
    void set_can_save(bool value) { can_save_ = value; }
    void add_photo(const UMat &);
    void save_photos();
    State state();
    bool reading(); // State::RUNNING
    bool stopped(); // State::EXIT
    bool paused();  // State::PAUSE
    bool filled();  // If there's enough values for calibration

private:
    cv::VideoCapture &cap_;
    std::uint64_t &iframe_;
    UMat &frame_;
    const std::vector<cv::Point3f> &obj_pt_;
    const std::vector<cv::Point2f> &img_pt_;
    cv::CommandLineParser &parser_;
    int argc_;
    char **argv_;
    State state_;
    std::vector<std::vector<cv::Point3f>> obj_pts_;
    std::vector<std::vector<cv::Point2f>> img_pts_;
    std::vector<cv::UMat> imgs_;
    unsigned delay_;
    bool can_save_;
    cv::Mat cam_mtx_{};
    cv::Mat dist_coefs_{};
    std::vector<cv::Mat> rvecs_{};
    std::vector<cv::Mat> tvecs_{};
    cv::Mat std_dev_int_{}; // Standard Deviation for Intrinsics
    cv::Mat std_dev_ext_{}; // Standard Deviation for Extrinsics
    cv::Mat view_errs_{};   // Errors per frame/view
    UMat pre_frame_{};
};

int main(int argc, char **argv)
{
    cv::CommandLineParser parser(argc, argv, parser_keys);
    parser.about("Camera Calibration with OpenCL support");
    if (parser.has("help"))
    {
        parser.printMessage();
        return 0;
    }

    const double threshold = parser.get<double>("threshold");
    const std::string save = parser.get<std::string>("save");
    const bool verbose = parser.get<bool>("verbose");
    const bool use_ocl = parser.get<bool>("use_ocl");
    cv::ocl::setUseOpenCL(use_ocl);
    if (use_ocl)
    {
        if (cv::ocl::haveOpenCL())
        {
            cv::ocl::Context ctx = cv::ocl::Context::getDefault();
            std::cout << "Using OpenCL, there are " << ctx.ndevices() << " devices\n";
        }
    }
    else
    {
        std::cout << "Not using OpenCL.\n";
    }

    const unsigned buf_size = parser.get<unsigned>("buf");
    const unsigned delay = parser.get<unsigned>("delay");
    UMat frame;
    UMat pre_frame; // Frame before processing
    cv::VideoCapture cap;
    const bool automatic = parser.get<bool>("auto");
    const bool extra = parser.get<bool>("extra");
    const bool subpixel = parser.get<bool>("subpixel");
    const bool gray = parser.get<bool>("gray");
    const bool gaussian = parser.get<bool>("gaussian");
    const int gauss_power = parser.get<int>("gauss_power");
    const bool show = parser.get<bool>("show");
    const bool spin = parser.get<bool>("spin");
    const bool cb_print = parser.get<bool>("cb_print");
    const bool cb_draw = parser.get<bool>("cb_draw");
    const int cb_cols = parser.get<int>("cb_cols");
    const int cb_rows = parser.get<int>("cb_rows");
    const cv::Size cb_fsz(cb_cols, cb_rows);
    const double cb_sz = parser.get<double>("cb_sz");
    if (!parser.check())
    {
        parser.printErrors();
        return 1;
    }
    std::cout << "Building chessboard " << cb_cols << "x" << cb_rows << "\n";
    const std::vector<cv::Point3f> &chess = create_chessboard(cb_cols, cb_rows, cb_sz);
    int fps = parser.get<int>("fps");
    int deviceID = parser.get<int>("cam"); // 0 = open default camera
    int apiID = parser.get<int>("api");    // 0 = autodetect default API
    if (!parser.check())
    {
        parser.printErrors();
        return 2;
    }

    if (parser.has("file"))
    {
        const auto &file = parser.get<std::string>("file");
        cap.open(file, apiID);
        std::cout << "Using file: " << file << '\n';
        std::cout << "Video resolution: " << cap.get(cv::CAP_PROP_FRAME_WIDTH) << "x" << cap.get(cv::CAP_PROP_FRAME_HEIGHT) << '\n';
    }
    else
    {
        int cam_width = parser.get<int>("cam_width");
        int cam_height = parser.get<int>("cam_height");
        int cam_focus = parser.get<int>("cam_focus");
        int cam_expo = parser.get<int>("cam_expo");
        double cam_expo_on = parser.get<int>("cam_expo_on");
        double cam_expo_off = parser.get<int>("cam_expo_off");
        cap.open(deviceID, apiID); // Until 5.X OpenCV this could not work properly
        cap.set(cv::CAP_PROP_FRAME_WIDTH, cam_width);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, cam_height);
        if (cam_focus >= 0)
        {
            std::cout << "Trying manual focus: " << cam_focus << "\n";
            cap.set(cv::CAP_PROP_AUTOFOCUS, 0);
            cap.set(cv::CAP_PROP_FOCUS, cam_focus);
        }
        else if (cam_focus < -1)
        {
            std::cout << "Trying autofocus\n";
            cap.set(cv::CAP_PROP_AUTOFOCUS, 1);
        }
        if (cam_expo >= 0)
        {
            std::cout << "Trying manual exposure: " << cam_expo << "\n";
            cap.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_off);
            cap.set(cv::CAP_PROP_EXPOSURE, cam_expo);
        }
        else if (cam_expo < -1)
        {
            std::cout << "Trying autoexposure\n";
            cap.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_on);
        }
        Mat test_frame;
        cap.read(test_frame);
        int cam_width_real = test_frame.cols;
        int cam_height_real = test_frame.rows;
        bool cw_setted = cam_width == cam_width_real;
        bool ch_setted = cam_height == cam_height_real;
        if (!cw_setted || !ch_setted)
        {
            std::cerr << "ERROR! Rejected camera size frame: " << cam_width << "x" << cam_height << "\n";
            cap.open(deviceID, apiID); // Until 5.X OpenCV this is not going to work properly
            cap.read(test_frame);
            cam_width_real = test_frame.cols;
            cam_height_real = test_frame.rows;
        }
        std::cout << "Using camera ID: " << deviceID << '\n';
        std::cout << "Camera resolution: " << cam_width_real << "x" << cam_height_real << "\n";
    }
    if (!parser.check())
    {
        parser.printErrors();
        // return 2;
    }
    if (!cap.isOpened())
    {
        std::cerr << "ERROR! Unable to open camera/video\n";
        return -1;
    }
    if (verbose)
    {
        std::cout << "API backend name: " << cap.getBackendName() << '\n';
    }
    auto interval = std::chrono::nanoseconds();
    if (fps > 0)
        interval = std::chrono::nanoseconds(std::int64_t(1.0 / fps * 1'000'000'000));
    std::cout << "Frame interval: " << interval.count() / 1'000'000'000.0 << "s\n";
    auto next_frame = Clock::now() + interval;
    std::vector<cv::Point2f> corners;
    std::uint64_t iframe = parser.get<std::uint64_t>("start_frame");
    App app{cap, iframe, frame, chess, corners, parser, argc, argv, buf_size, delay};
    bool reading = app.reading();

    std::cout << "\n<<< Start processing >>>\n";
    if (show)
    {
        app.print_controls();
    }
    app.skip_frames(iframe);
    for (;;)
    {
        auto start = Clock::now();
        reading = app.reading();
        if (app.stopped())
        {
            break;
        }
        if (reading)
            ++iframe;
        bool has_frame = reading ? app.read(frame)
                                 : true;
        if (frame.empty())
        {
            std::cerr << "ERROR! blank frame grabbed\n";
            break;
        }
        if (!has_frame)
        {
            std::cout << "Ending..." << '\n';
            break;
        }
        if (reading)
        {
            // Filters
            if (gray)
            {
                cv::cvtColor(frame, frame, cv::COLOR_BGR2GRAY);
            }
            if (gaussian)
            {
                cv::GaussianBlur(frame, frame, {gauss_power, gauss_power}, 0);
            }
        }
        bool found = reading ? app.findChessboardCornersSB(frame, cb_fsz, corners, cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY)
                             : false; // No new frame, no analyze to be perform
        if (found)
        {
            std::cout << "On frame " << iframe << " chessboard was founed!\n";
            if (subpixel)
            {
                if (!gray)
                {
                    UMat gframe;
                    cv::cvtColor(frame, gframe, cv::COLOR_BGR2GRAY);
                    cv::cornerSubPix(gframe, corners, {11, 11}, {-1, -1}, cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
                }
                else
                {
                    cv::cornerSubPix(frame, corners, {11, 11}, {-1, -1}, cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
                }
            }
            if (cb_draw)
            {
                cv::drawChessboardCorners(frame, cb_fsz, corners, found);
            }
            if (cb_print)
            {
                for (const auto &corner : corners)
                {
                    std::cout << "{" << corner.x << ", " << corner.y << "}\n";
                }
            }
            if (automatic)
            {
                app.save_for_calibration();
                if (app.filled())
                {
                    break;
                }
            }
        }
        if (show)
        {
            imshow(win_name, frame);
            app.handle_key_event();
        }
        if (fps > 0)
        {
            std::this_thread::sleep_until(next_frame);
            next_frame += interval;
        }
        if (spin)
        {
            app.spinner();
        }
        if (verbose)
        {
            std::cout << "Loop in " << (Clock::now() - start).count() / 1'000'000'000.f << "s\n";
        }
    }
    app.set_can_save(false);
    app.calibrate(extra);
    if (threshold > 0.0)
    {
        std::cout << "Performing a second phase calibration with threshold " << threshold << "\n";
        app.calibrate_2nd(extra, cv::CALIB_USE_INTRINSIC_GUESS);
    }
    if (!save.empty())
    {
        std::cout << "Saving photos.\n"; // << threshold << "\n";
        auto filepath = fs::path(save);
        if (!fs::is_directory(filepath))
        {
            fs::create_directory(filepath);
        }
        app.save_photos();
    }
    return 0;
}

const std::vector<std::string> keys_full_args = {
    "file", "output", "api", "start_frame", "fps", "buf", "delay", "threshold", "save", "save_ext",
    "cb_cols", "cb_rows", "cb_size", "cb_draw", "cb_print",
    "cam", "cam_width", "cam_height", "cam_focus", "cam_expo", "cam_expo_off", "cam_expo_on",
    "show", "auto", "extra", "subpixel", "use_ocl", "verbose", "spin", "gray", "gaussian", "gauss_power"};
const std::string parser_keys =
    "{help h usage ?   |          | Print this message }"
    "{file f           |          | File to use instead of webcam }"
    "{output o         |calib.yaml| Filename for output calibration }"
    "{api              |0         | API backend, 0 for automatic detection }"
    "{start_frame      |0         | Where to start or skip initial frames }"
    "{fps              |60        | FPS to reproduce video file, 0 or negative values makes the video run as fast as posible }"
    "{buf              |30        | Buffer size for storing images, just for reserve memory ahead of time }"
    "{delay            |200       | Delay when saving an image in milliseconds }"
    "{threshold thresh |0.0       | Acceptance value of RMS when doing a second phase calibration, 0.0 or negative values means no second phase is executed }"
    "{save             |          | Specify a directory where to save capture frames, directory is created if not exists }"
    "{save_ext         |png       | Photo extension when saving images }"

    "{cb_cols          |7         | ChessBoard columns }"
    "{cb_rows          |6         | ChessBoard rows }"
    "{cb_size cb_sz    |0.034     | ChessBoard square size }"
    "{cb_draw cb_show  |false     | Detected chessboard draw on image }"
    "{cb_print         |false     | Print points of the detected chessboard }"

    "{cam              |0         | ID of the camera device }"
    "{cam_width        |1280      | Request camera width }"
    "{cam_height       |720       | Request camera height }"
    "{cam_focus        |-1        | Request manual focus, on -1 no configuration is perform, on -2 force to be autofocus }"
    "{cam_expo         |-1        | Request manual exposure, on -1 no configuration is perform, on -2 force to be autoexposure using 'cam_autoexpo' }"
    "{cam_expo_off     |0.25      | Value use for turn off autoexposure, it depends on the capture api backend used }"
    "{cam_expo_on      |0.75      | Value use for turn on autoexposure, it depends on the capture api backend used }"

    "{show             |false     | Show video/stream }"
    "{auto             |false     | Adding frames for automatic calibration, no more frames than 'buf' }"
    "{extra            |false     | Print extra information for calibration }"
    "{subpixel         |false     | Refine sub-pixel accuracy }"
    "{use_ocl          |false     | Use OpenCL to improve speed on processing }"
    "{verbose          |false     | Print extra information }"
    "{spin             |false     | Print spinner }"
    "{gray             |false     | Apply a gray filter }"
    "{gaussian         |false     | Apply a gaussian filter }"
    "{gauss_power      |3         | When applying gaussian filter, how force should be used. This number must be odd }";

inline std::vector<cv::Point3f> create_chessboard(int cb_cols, int cb_rows, double cb_sz)
{
    std::vector<cv::Point3f> result;
    result.reserve(cb_cols * cb_rows);
    for (int i = 0; i < cb_rows; i++)
    {
        for (int j = 0; j < cb_cols; j++)
        {
            result.emplace_back(j * cb_sz, i * cb_sz, 0);
        }
    }
    return result;
}

inline void spinner(std::uint64_t time)
{
    char spin[] = "*\r";
    char *s = spin;
    int i = time % 4;
    switch (i)
    {
    case 0:
        *s = '-';
        break;
    case 1:
        *s = '\\';
        break;
    case 2:
        *s = '|';
        break;
    case 3:
        *s = '/';
        break;
    default:
        break;
    }
    std::cout << spin;
    std::cout.flush();
}

inline void skip_frames(cv::VideoCapture &cap, std::uint64_t frames)
{
    for (std::uint64_t i = 0; i < frames; ++i)
        cap.grab();
}

inline void print_controls()
{
    std::cout << "Controls on video\n";
    std::cout << " - SPACE/Left click: Pause/Resume video or capturing\n";
    std::cout << " - q/Q/ESC/Right click: Quit recording/playing video, a calibration is perform if there are frames\n";
    std::cout << " - s/S: Skip 30/60 frames\n";
    std::cout << " - a/A: Add frame for calibration\n";
    std::cout << '\n';
}

bool App::read_next_frame()
{
    return cap_.read(frame_);
}

void App::skip_frames(std::uint64_t frames)
{
    ::skip_frames(this->cap_, frames);
}

void App::spinner()
{
    ::spinner(this->iframe_);
}

void App::print_controls()
{
    ::print_controls();
}

App::State App::state()
{
    return state_;
}

bool App::reading()
{
    return state_ == State::RUNNING;
}

bool App::stopped()
{
    return state_ == State::EXIT;
}

bool App::paused()
{
    return state_ == State::PAUSE;
}

bool App::filled()
{
    return obj_pts_.size() == obj_pts_.capacity();
}

void App::save_for_calibration()
{
    obj_pts_.push_back(obj_pt_);
    img_pts_.push_back(img_pt_);
    add_photo(pre_frame_);
    std::cout << "Saving frame";
    for (int i = 0; i < 3; i++)
    {
        std::cout << ".";
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ / 3));
    }
    std::cout << '\n';
    std::cout << "Frames saved: " << obj_pts_.size() << "/" << obj_pts_.capacity() << '\n';
}

void App::check_save_for_calibration()
{
    if (can_save_)
    {
        save_for_calibration();
    }
    else
    {
        std::cout << "Skipping saving, not found chess board\n";
    }
}

void App::calibrate(bool extra, int flags)
{
    if (obj_pts_.empty())
    {
        std::cerr << "ERROR! No detections for calibration\n";
        return;
    }
    bool verbose = parser_.get<bool>("verbose");
    int frame_width = frame_.cols;
    int frame_height = frame_.rows;
    double rms = cv::calibrateCamera(
        obj_pts_,
        img_pts_,
        cv::Size(frame_width, frame_height),
        cam_mtx_,
        dist_coefs_,
        rvecs_,
        tvecs_,
        std_dev_int_,
        std_dev_ext_,
        view_errs_,
        flags);
    std::cout << "\nCalibration done.\n";
    const auto &filename = parser_.get<std::string>("output");
    cv::FileStorage fs(filename, cv::FileStorage::WRITE);
    if (parser_.has("file"))
    {
        fs << "source" << parser_.get<std::string>("file");
    }
    else
    {
        std::ostringstream source;
        source << "camera(" << parser_.get<int>("cam") << ")";
        fs << "source" << source.str();
    }
    fs << "source_width" << frame_width;
    fs << "source_height" << frame_height;
    fs << "source_api_backend" << cap_.getBackendName();
    std::vector<std::string> cmd_args;
    cmd_args.reserve(argc_);
    for (int i = 1; i < argc_; i++)
    {
        cmd_args.emplace_back(argv_[i]);
    }
    std::sort(cmd_args.begin(), cmd_args.end());
    std::ostringstream imploded, imploded_full;
    std::copy(cmd_args.begin(), cmd_args.end(), std::ostream_iterator<std::string>(imploded, " "));
    fs << "cmd_args" << imploded.str();
    cmd_args = keys_full_args;
    for (auto &arg : cmd_args)
    {
        arg = "--" + arg + "=" + parser_.get<std::string>(arg);
    }
    std::copy(cmd_args.begin(), cmd_args.end(), std::ostream_iterator<std::string>(imploded_full, " "));
    fs << "cmd_all_args" << imploded_full.str();
    fs << "used_frames" << (int)obj_pts_.size();
    if (verbose)
        std::cout << "RMS error: " << rms << "\n";
    fs << "rms" << rms;
    if (verbose)
        std::cout << "Camera Matrix:\n"
                  << cam_mtx_ << "\n";
    fs << "camera_matrix" << cam_mtx_;
    if (verbose)
        std::cout << "Distortion Coefficients:\n"
                  << dist_coefs_ << "\n";
    fs << "distortion_coefficients" << dist_coefs_;
    if (extra)
    {
        if (verbose)
            std::cout << "Standard Deviation for Intrinsics:\n"
                      << std_dev_int_ << "\n";
        fs << "std_dev_intrinsics" << std_dev_int_;
        if (verbose)
            std::cout << "Standard Deviation for Extrinsics:\n"
                      << std_dev_ext_ << "\n";
        fs << "std_dev_extrinsics" << std_dev_ext_;
        if (verbose)
            std::cout << "Errors per frame/view:\n"
                      << view_errs_ << "\n";
        fs << "per_view_errors" << view_errs_;
    }
    std::cout << "Calibration information save on '" << filename << "'\n";
}

void App::calibrate_2nd(bool extra, int flags)
{
    // Discard the bad ones
    std::string save = parser_.get<std::string>("save");
    double threshold = parser_.get<double>("threshold");
    std::size_t i = 0;
    std::size_t org_size = obj_pts_.size(); // Original size
    for (auto iter = view_errs_.begin<double>(); iter < view_errs_.end<double>(); ++iter, ++i)
    {
        if (*iter > threshold)
        {
            obj_pts_.erase(obj_pts_.begin() + i);
            img_pts_.erase(img_pts_.begin() + i);
            if (!save.empty())
                imgs_.erase(imgs_.begin() + i);
            --i; // One less element, so index has changed
        }
    }
    if (org_size != obj_pts_.size())
    {
        calibrate(extra, flags);
    }
    else
    {
        std::cout << "No need to do a second calibration using a threshold " << threshold << '\n';
    }
}

void App::add_photo(const UMat &img)
{
    imgs_.push_back(img);
}

void App::save_photos()
{
    auto dir = parser_.get<std::string>("save");
    auto ext = parser_.get<std::string>("save_ext");
    for (std::size_t i = 0; i < imgs_.size(); ++i)
    {
        std::ostringstream filename;
        filename << dir << "/" << std::setfill('0') << std::setw(6) << i << '.' << ext;
        std::cout << filename.str() << "...\r";
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_));
        cv::imwrite(filename.str(), imgs_[i]);
    }
}

App::App(cv::VideoCapture &cap, std::uint64_t &iframe, UMat &frame, const std::vector<cv::Point3f> &obj_pt, const std::vector<cv::Point2f> &img_pt, cv::CommandLineParser &parser, int argc, char **argv, unsigned buf_sz, unsigned delay)
    : cap_{cap}, iframe_{iframe}, frame_{frame}, obj_pt_{obj_pt}, img_pt_{img_pt}, parser_{parser}, argc_{argc}, argv_{argv}, state_{State::RUNNING}, delay_{delay}, can_save_{false}
{
    obj_pts_.reserve(buf_sz);
    img_pts_.reserve(buf_sz);
    imgs_.reserve(buf_sz);
    bool show = parser_.get<bool>("show");
    if (show)
    {
        cv::Mat splash = cv::Mat::zeros(500, 500, CV_8UC3); // Splash screen
        cv::imshow(win_name, splash);
        cv::setMouseCallback(win_name, [](int event, int, int, int, void *userdata)
                             {
            cv::MouseEventTypes mev = static_cast<cv::MouseEventTypes>(event);
            if ( mev == cv::MouseEventTypes::EVENT_LBUTTONUP )
            {
                App* self = reinterpret_cast<App*>(userdata);
                self->check_save_for_calibration();
            }
            else if ( mev == cv::MouseEventTypes::EVENT_RBUTTONUP )
            {
                App* self = reinterpret_cast<App*>(userdata);
                self->set_state(App::State::EXIT);
            } }, this);
    }
}

bool App::read(cv::UMat &image)
{
    bool result = cap_.read(image);
    pre_frame_ = image.clone();
    return result;
}

bool App::findChessboardCornersSB(cv::InputArray image, cv::Size patternSize, cv::OutputArray corners, int flags)
{
    can_save_ = cv::findChessboardCornersSB(image, patternSize, corners, flags);
    return can_save_;
}

void App::handle_key_event()
{
    // TODO: Improve with a map
    char key = cv::waitKey(5);
    if (key == 'q' || key == 'Q' || key == 27) // q/Q/ESC
    {
        state_ = State::EXIT;
    }
    if (key == ' ') // SPACE
    {
        if (reading())
        {
            state_ = State::PAUSE;
            std::cout << "On Pause, for resume press SPACE.\n";
        }
        else if (state_ == State::PAUSE)
        {
            state_ = State::RUNNING;
            std::cout << "On Resume, for pause press SPACE.\n";
        }
    }
    if (key == 's')
    {
        skip_frames(30UL);
        iframe_ += 30UL;
        if (paused())
            read_next_frame();
    }
    if (key == 'S')
    {
        skip_frames(60UL);
        iframe_ += 60UL;
        if (paused())
            read_next_frame();
    }
    if (key == 'a' || key == 'A')
    {
        check_save_for_calibration();
    }
}