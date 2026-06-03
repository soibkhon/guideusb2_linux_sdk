// ROS2 driver node for Guide PLUG417 thermal cameras.
//
// Publishes:
//   ~/image_raw          sensor_msgs/Image  encoding=mono16 (raw Y16 LE)
//   ~/image_color        sensor_msgs/Image  encoding=rgb8 (palette-mapped)
//   ~/temperature_center sensor_msgs/Temperature (5x5 mean at frame centre)
//
// Parameters:
//   serial_port            string   /dev/ttyACM0
//   resolution.width       int      384
//   resolution.height      int      288
//   palette                int      0=white-hot … 9=black-hot
//   thermography.emissivity int     95
//   thermography.range_high bool    false (-20..150°C); true=-20..800°C
//   thermography.distance  int      1
//   publish_color          bool     true
//   refit_period_s         double   2.0  (camera linear cal refit)
//
// Skeleton: lifecycle, camera_info, diagnostic_updater, dynamic
// reconfigure for all PLUG417 settings come later — see SDK README task
// list. This is enough to start integrating into a ROS2 stack.

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/temperature.hpp>

#include <guideusb2/guideusb2.hpp>

using namespace std::chrono_literals;
namespace g2 = guideusb2;

class GuideUsb2Node : public rclcpp::Node {
public:
    GuideUsb2Node() : Node("guideusb2_node") {
        // Parameters.
        serial_port_  = declare_parameter("serial_port",  std::string("/dev/ttyACM0"));
        width_        = declare_parameter("resolution.width",  384);
        height_       = declare_parameter("resolution.height", 288);
        palette_id_   = declare_parameter("palette",      0);
        publish_color_= declare_parameter("publish_color", true);
        refit_period_ = declare_parameter("refit_period_s", 2.0);
        cfg_.emissivity      = static_cast<uint8_t>(declare_parameter("thermography.emissivity", 95));
        cfg_.temp_range_high = declare_parameter("thermography.range_high", false);
        cfg_.distance        = static_cast<uint8_t>(declare_parameter("thermography.distance", 1));

        pub_raw_   = create_publisher<sensor_msgs::msg::Image>("~/image_raw", rclcpp::SensorDataQoS());
        pub_color_ = create_publisher<sensor_msgs::msg::Image>("~/image_color", rclcpp::SensorDataQoS());
        pub_temp_  = create_publisher<sensor_msgs::msg::Temperature>("~/temperature_center", 10);

        // Open + configure + start.
        g2::DeviceInfo info;
        info.resolution  = {width_, height_};
        info.video_mode  = g2::VideoMode::Y16ParamYUV;
        info.serial_port = serial_port_;
        camera_ = std::make_unique<g2::Camera>(info);

        try {
            camera_->configure_thermography(cfg_);
        } catch (const g2::Error& e) {
            RCLCPP_WARN(get_logger(), "configure_thermography failed: %s — proceeding without", e.what());
        }

        camera_->start(
            [this](const g2::Frame& f) { on_frame(f); },
            [this](g2::ConnectStatus s) {
                RCLCPP_INFO(get_logger(), "stream %s",
                            s == g2::ConnectStatus::Connected ? "up" : "down");
            });

        refit_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::duration<double>(refit_period_)),
            [this]{ refit_temperature(); });

        RCLCPP_INFO(get_logger(),
                    "guideusb2_node up: %dx%d, serial=%s, palette=%d",
                    width_, height_, serial_port_.c_str(), palette_id_);
    }

    ~GuideUsb2Node() override {
        if (camera_) camera_->stop();
    }

private:
    void on_frame(const g2::Frame& f) {
        const auto now = this->get_clock()->now();

        // mono16 raw
        if (pub_raw_->get_subscription_count() > 0) {
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = now;
            msg->header.frame_id = "thermal_optical_frame";
            msg->height = f.height;
            msg->width  = f.width;
            msg->encoding = "mono16";
            msg->is_bigendian = 0;
            msg->step = f.width * 2;
            msg->data.resize(f.y16.size() * 2);
            std::memcpy(msg->data.data(), f.y16.data(), f.y16.size() * 2);
            pub_raw_->publish(std::move(msg));
        }

        if (publish_color_ && pub_color_->get_subscription_count() > 0) {
            std::vector<uint8_t> rgb(f.y16.size() * 3);
            g2::PaletteOptions opt; opt.auto_range = true;
            g2::apply_palette(f.y16, rgb,
                              static_cast<g2::Palette>(palette_id_), opt);
            auto msg = std::make_unique<sensor_msgs::msg::Image>();
            msg->header.stamp = now;
            msg->header.frame_id = "thermal_optical_frame";
            msg->height = f.height;
            msg->width  = f.width;
            msg->encoding = "rgb8";
            msg->step = f.width * 3;
            msg->data = std::move(rgb);
            pub_color_->publish(std::move(msg));
        }

        // Centre 5x5 temperature.
        if (pub_temp_->get_subscription_count() > 0) {
            const int cy = f.height / 2, cx = f.width / 2;
            double sum = 0; int n = 0;
            for (int dy = -2; dy <= 2; ++dy) {
                for (int dx = -2; dx <= 2; ++dx) {
                    size_t idx = static_cast<size_t>(cy+dy)*f.width + (cx+dx);
                    if (idx < f.y16.size()) { sum += f.y16[idx]; ++n; }
                }
            }
            const double y_mean = sum / std::max(1, n);
            sensor_msgs::msg::Temperature t;
            t.header.stamp = now;
            t.header.frame_id = "thermal_optical_frame";
            {
                std::lock_guard<std::mutex> g(cal_mu_);
                t.temperature = cal_.ready() ? cal_.temp_of(static_cast<uint16_t>(y_mean))
                                             : std::numeric_limits<double>::quiet_NaN();
            }
            t.variance = 0.0;  // unknown
            pub_temp_->publish(t);
        }

        latest_frame_.assign(f.y16.begin(), f.y16.end());  // for refit
    }

    void refit_temperature() {
        if (!camera_) return;
        auto st = camera_->serial().query_temp_status(1, 0.8);
        if (!st) return;
        std::lock_guard<std::mutex> g(cal_mu_);
        if (!latest_frame_.empty()) cal_.fit(latest_frame_, *st);
    }

    std::string serial_port_;
    int    width_, height_, palette_id_;
    bool   publish_color_;
    double refit_period_;
    g2::Camera::ThermographyConfig cfg_;

    std::unique_ptr<g2::Camera> camera_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       pub_raw_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr       pub_color_;
    rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr pub_temp_;
    rclcpp::TimerBase::SharedPtr refit_timer_;

    std::mutex cal_mu_;
    g2::CameraLinearCal cal_;
    std::vector<uint16_t> latest_frame_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GuideUsb2Node>());
    rclcpp::shutdown();
    return 0;
}
