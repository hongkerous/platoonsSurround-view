#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>

#include <linux/input.h>
#include <libevdev/libevdev.h>
#include <linux/joystick.h>

#include <string>
#include <vector>
#include <memory>
#include <optional>
#include <chrono>
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <iostream>

using namespace std::chrono_literals;

namespace {
struct DeviceHandle {
    int fd{ -1 };
    libevdev* dev{ nullptr };
    DeviceHandle() = default;
    DeviceHandle(const DeviceHandle&) = delete;
    DeviceHandle& operator=(const DeviceHandle&) = delete;
    DeviceHandle(DeviceHandle&& other) noexcept {
        fd = other.fd; dev = other.dev;
        other.fd = -1; other.dev = nullptr;
    }
    DeviceHandle& operator=(DeviceHandle&& other) noexcept {
        if (this != &other) {
            if (dev) { libevdev_free(dev); dev = nullptr; }
            if (fd >= 0) { close(fd); fd = -1; }
            fd = other.fd; dev = other.dev;
            other.fd = -1; other.dev = nullptr;
        }
        return *this;
    }
    ~DeviceHandle(){
        if(dev){ libevdev_free(dev); dev = nullptr; }
        if(fd>=0){ close(fd); fd = -1; }
    }
};

static int parse_abs_code(const std::string& name){
    std::string n; n.resize(name.size());
    std::transform(name.begin(), name.end(), n.begin(), ::toupper);
    if(n=="ABS_X") return ABS_X;
    if(n=="ABS_Y") return ABS_Y;
    if(n=="ABS_Z") return ABS_Z;
    if(n=="ABS_RX") return ABS_RX;
    if(n=="ABS_RY") return ABS_RY;
    if(n=="ABS_RZ") return ABS_RZ;
    return ABS_X; // default
}

std::optional<DeviceHandle> open_device_by_name_keywords(const std::vector<std::string>& paths,
                                                         const std::vector<std::string>& keywords)
{
    for (const auto& path : paths) {
        int fd = open(path.c_str(), O_RDONLY|O_NONBLOCK);
        if (fd < 0) continue;
        libevdev* dev = nullptr;
        if (libevdev_new_from_fd(fd, &dev) == 0 && dev) {
            std::string name = libevdev_get_name(dev) ? libevdev_get_name(dev) : "";
            std::string lower = name; std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
            bool match=false;
            for (const auto& k : keywords) {
                if (lower.find(k) != std::string::npos) { match=true; break; }
            }
            if (match) {
                DeviceHandle h; h.fd = fd; h.dev = dev; return h;
            }
        }
        if (dev) libevdev_free(dev);
        if (fd>=0) close(fd);
    }
    return std::nullopt;
}

std::vector<std::string> list_event_paths_by_id(){
    std::vector<std::string> out;
    try{
        for (auto& p : std::filesystem::directory_iterator("/dev/input/by-id")) {
            try{
                if (std::filesystem::is_symlink(p)) {
                    std::string path = std::filesystem::canonical(p).string();
                    if (path.find("/event") != std::string::npos) out.push_back(path);
                }
            }catch(...){}
        }
    }catch(...){}
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<std::string> list_event_paths_flat(){
    std::vector<std::string> out;
    try{
        for (auto& p : std::filesystem::directory_iterator("/dev/input")) {
            try{
                if (p.path().filename().string().rfind("event",0)==0) {
                    out.push_back(p.path().string());
                }
            }catch(...){}
        }
    }catch(...){}
    std::sort(out.begin(), out.end());
    return out;
}

float clampf(float v, float lo, float hi){ return std::max(lo, std::min(hi, v)); }
}

class ControllerReaderNode : public rclcpp::Node {
public:
    ControllerReaderNode() : Node("controller_reader") {
        this->declare_parameter<std::vector<std::string>>("wheel_keywords", {"g27","logitech","wheel"});
        this->declare_parameter<std::vector<std::string>>("pedal_keywords", {"fanatec","clubsport","pedal"});
        this->declare_parameter<std::string>("joy_frame_id", "");
        this->declare_parameter<double>("hz", 60.0);
        this->declare_parameter<std::string>("wheel_event", "");
        this->declare_parameter<std::string>("pedal_event", "");
        this->declare_parameter<std::string>("steer_code", "ABS_X");
        this->declare_parameter<bool>("grab_wheel", false);
        this->declare_parameter<double>("steer_deadzone", 0.02);
        this->declare_parameter<double>("pedal_deadzone", 0.02);
        this->declare_parameter<std::string>("wheel_js", "");
        this->declare_parameter<int>("wheel_js_axis", 0);

        //joy_pub_ = this->create_publisher<sensor_msgs::msg::Joy>("/controller/joy", 10);
        steer_pub_ = this->create_publisher<std_msgs::msg::Float32>("/cockpit_steer", 10);
        brake_pub_ = this->create_publisher<std_msgs::msg::Float32>("/cockpit_brake", 10);
        throttle_pub_ = this->create_publisher<std_msgs::msg::Float32>("/cockpit_throttle", 10);

        double hz = this->get_parameter("hz").as_double();
        double period_sec = 1.0 / std::max(1.0, hz);
        period_ = std::chrono::duration<double>(period_sec);

        steer_deadzone_ = static_cast<float>(this->get_parameter("steer_deadzone").as_double());
        pedal_deadzone_ = static_cast<float>(this->get_parameter("pedal_deadzone").as_double());

        open_devices();

        timer_ = this->create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period_),
                                         std::bind(&ControllerReaderNode::on_timer, this));
    }

private:
    static std::optional<DeviceHandle> open_exact_event(const std::string& path){
        int fd = open(path.c_str(), O_RDONLY|O_NONBLOCK);
        if (fd < 0) return std::nullopt;
        libevdev* dev = nullptr;
        if (libevdev_new_from_fd(fd, &dev) != 0 || !dev) { if(fd>=0) close(fd); return std::nullopt; }
        DeviceHandle h; h.fd = fd; h.dev = dev; return h;
    }

    void drain_sync(libevdev* dev){
        input_event ev;
        while (true) {
            int rc = libevdev_next_event(dev, LIBEVDEV_READ_FLAG_SYNC, &ev);
            if (rc == LIBEVDEV_READ_STATUS_SYNC) {
                // consume sync events
                continue;
            }
            if (rc == -EAGAIN || rc == LIBEVDEV_READ_STATUS_SUCCESS || rc < 0) {
                break;
            }
        }
    }

    void open_js(){
        std::string js = this->get_parameter("wheel_js").as_string();
        if (js.empty()) return;
        wheel_js_axis_ = this->get_parameter("wheel_js_axis").as_int();
        wheel_js_fd_ = open(js.c_str(), O_RDONLY | O_NONBLOCK);
        if (wheel_js_fd_ < 0) {
            RCLCPP_WARN(this->get_logger(), "Failed to open joystick %s", js.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(), "Opened joystick %s axis=%d", js.c_str(), wheel_js_axis_);
        }
    }

    void open_devices(){
        std::vector<std::string> wheel_keys = this->get_parameter("wheel_keywords").as_string_array();
        std::vector<std::string> pedal_keys = this->get_parameter("pedal_keywords").as_string_array();

        std::string wheel_event = this->get_parameter("wheel_event").as_string();
        std::string pedal_event = this->get_parameter("pedal_event").as_string();

        std::vector<std::string> id_paths = list_event_paths_by_id();
        std::vector<std::string> flat_paths = list_event_paths_flat();

        if (!wheel_event.empty()) {
            wheel = open_exact_event(wheel_event);
            if (!wheel) RCLCPP_WARN(this->get_logger(), "Failed to open wheel_event %s", wheel_event.c_str());
        }
        if (!pedal_event.empty()) {
            pedal = open_exact_event(pedal_event);
            if (!pedal) RCLCPP_WARN(this->get_logger(), "Failed to open pedal_event %s", pedal_event.c_str());
        }

        auto try_open = [&](const std::vector<std::string>& keys) -> std::optional<DeviceHandle> {
            auto h = open_device_by_name_keywords(id_paths, keys);
            if (!h) h = open_device_by_name_keywords(flat_paths, keys);
            return h;
        };

        if (!wheel) wheel = try_open(wheel_keys);
        if (!wheel) RCLCPP_WARN(this->get_logger(), "Wheel event device not found");

        if (!pedal) pedal = try_open(pedal_keys);
        if (!pedal) RCLCPP_WARN(this->get_logger(), "Pedal event device not found");

        // optional grab
        bool grab = this->get_parameter("grab_wheel").as_bool();
        if (wheel && grab) {
            int gr = libevdev_grab(wheel->dev, LIBEVDEV_GRAB);
            if (gr != 0) RCLCPP_WARN(this->get_logger(), "Wheel grab failed: %d", gr);
        }

        // steering axis selection
        has_steer_axis_ = false;
        int requested_code = parse_abs_code(this->get_parameter("steer_code").as_string());
        if (wheel) {
            drain_sync(wheel->dev);
            if (libevdev_has_event_code(wheel->dev, EV_ABS, requested_code)) {
                steer_code_ = requested_code; has_steer_axis_ = true;
            } else {
                const int candidates[] = { ABS_RX, ABS_X, ABS_Z, ABS_RZ };
                for (int c : candidates) {
                    if (libevdev_has_event_code(wheel->dev, EV_ABS, c)) { steer_code_ = c; has_steer_axis_ = true; break; }
                }
            }
            if (has_steer_axis_) {
                const input_absinfo* ai = libevdev_get_abs_info(wheel->dev, steer_code_);
                if (ai) {
                    RCLCPP_INFO(this->get_logger(), "Wheel dev='%s' steer_code=%d range=[%d,%d]",
                                libevdev_get_name(wheel->dev), steer_code_, ai->minimum, ai->maximum);
                    last_steer_raw_ = libevdev_get_event_value(wheel->dev, EV_ABS, steer_code_);
                }
            } else {
                RCLCPP_WARN(this->get_logger(), "No steering ABS axis found on wheel device");
            }
        }

        if (pedal) {
            drain_sync(pedal->dev);
            if (libevdev_has_event_code(pedal->dev, EV_ABS, ABS_X)) throttle_code_ = ABS_X;
            if (libevdev_has_event_code(pedal->dev, EV_ABS, ABS_Y)) brake_code_ = ABS_Y;
            RCLCPP_INFO(this->get_logger(), "Pedal dev='%s' thr_code=%d brk_code=%d",
                        libevdev_get_name(pedal->dev), throttle_code_, brake_code_);
        }

        // open joystick fallback if requested
        open_js();
    }

    static float normalize_axis(const input_absinfo* ai, int value, float deadzone){
        if (!ai) return 0.0f;
        int lo = ai->minimum;
        int hi = ai->maximum;
        if (hi == lo) return 0.0f;
        float x = (value - lo) / static_cast<float>(hi - lo);
        if (x < deadzone) return 0.0f;
        return clampf(x, 0.0f, 1.0f);
    }

    void poll_devices(){
        // steer via evdev
        if (wheel && has_steer_axis_) {
            bool updated=false;
            while (true) {
                input_event ev;
                int rc = libevdev_next_event(wheel->dev, LIBEVDEV_READ_FLAG_NORMAL, &ev);
                if (rc == -EAGAIN) { break; }
                if (rc < 0) { break; }
                if (ev.type == EV_ABS && ev.code == steer_code_) {
                    last_steer_raw_ = ev.value;
                    updated = true;
                }
            }
            if (!updated) {
                int val = libevdev_get_event_value(wheel->dev, EV_ABS, steer_code_);
                last_steer_raw_ = val;
            }
        }
        // steer via joystick fallback if no evdev axis
        if (!has_steer_axis_ && wheel_js_fd_ >= 0) {
            struct js_event jse;
            while (true) {
                ssize_t n = read(wheel_js_fd_, &jse, sizeof(jse));
                if (n < 0) { break; }
                // accept both INIT and normal events
                if ((jse.type & JS_EVENT_AXIS)) {
                    if (wheel_js_axis_ < 0) {
                        wheel_js_axis_ = jse.number;
                        RCLCPP_INFO(this->get_logger(), "Auto-selected joystick axis=%d", wheel_js_axis_);
                    }
                    if (jse.number == wheel_js_axis_) {
                        last_steer_raw_js_ = jse.value; // -32767..32767
                        //RCLCPP_DEBUG(this->get_logger(), "JS axis=%d value=%d", jse.number, (int)jse.value);
                    }
                }
            }
        }
        // pedals via evdev
        if (pedal) {
            while (true) {
                input_event ev;
                int rc = libevdev_next_event(pedal->dev, LIBEVDEV_READ_FLAG_NORMAL, &ev);
                if (rc == -EAGAIN) { break; }
                if (rc < 0) { break; }
                if (ev.type == EV_ABS && ev.code == throttle_code_) { last_thr_raw_ = ev.value; }
                if (ev.type == EV_ABS && ev.code == brake_code_)    { last_brk_raw_ = ev.value; }
            }
        }
    }

    void on_timer(){
        poll_devices();

        float steer = 0.0f;
        if (wheel && has_steer_axis_) {
            const input_absinfo* ai = libevdev_get_abs_info(wheel->dev, steer_code_);
            if (ai) {
                int lo = ai->minimum, hi = ai->maximum;
                if (hi != lo) {
                    float v = (last_steer_raw_ - lo) / static_cast<float>(hi - lo);
                    float s = 2.0f * v - 1.0f;
                    if (std::abs(s) < steer_deadzone_) s = 0.0f;
                    steer = clampf(s, -1.0f, 1.0f);
                }
            }
        } else if (wheel_js_fd_ >= 0) {
            // map -32767..32767 -> -1..1
            float s = 0.0f;
            if (last_steer_raw_js_ <= -32767) s = -1.0f;
            else if (last_steer_raw_js_ >= 32767) s = 1.0f;
            else s = static_cast<float>(last_steer_raw_js_) / 32767.0f;
            if (std::abs(s) < steer_deadzone_) s = 0.0f;
            steer = clampf(s, -1.0f, 1.0f);
        }

        float thr = 0.0f, brk = 0.0f;
        if (pedal) {
            const input_absinfo* ai_t = libevdev_get_abs_info(pedal->dev, throttle_code_);
            const input_absinfo* ai_b = libevdev_get_abs_info(pedal->dev, brake_code_);
            thr = normalize_axis(ai_t, last_thr_raw_, pedal_deadzone_);
            brk = normalize_axis(ai_b, last_brk_raw_, pedal_deadzone_);
        }

        std::cout << "steer: " << steer << " throttle: " << thr << " brake: " << brk
                  << " (raw_steer=" << last_steer_raw_ << ", js=" << last_steer_raw_js_ << ")" << std::endl;
        std_msgs::msg::Float32 s; s.data = steer; steer_pub_->publish(s);
        std_msgs::msg::Float32 b; b.data = brk * 5.0f;   brake_pub_->publish(b);
        std_msgs::msg::Float32 t; t.data = thr;   throttle_pub_->publish(t);
    }

    // devices
    std::optional<DeviceHandle> wheel;
    std::optional<DeviceHandle> pedal;
    int steer_code_ = ABS_X;
    int throttle_code_ = ABS_X;
    int brake_code_ = ABS_Y;
    bool has_steer_axis_ = false;

    int last_steer_raw_ = 0;
    int last_thr_raw_ = 0;
    int last_brk_raw_ = 0;

    // joystick fallback
    int wheel_js_fd_ = -1;
    int wheel_js_axis_ = 0;
    int16_t last_steer_raw_js_ = 0;

    float steer_deadzone_ = 0.02f;
    float pedal_deadzone_ = 0.02f;

    //rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steer_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr brake_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr throttle_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::chrono::duration<double> period_;
};

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ControllerReaderNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
