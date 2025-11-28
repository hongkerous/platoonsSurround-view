#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

class FrontCamNode : public rclcpp::Node {
public:
    FrontCamNode()
    : rclcpp::Node("cockpit_front_cam")
    {
        input_topic_ = this->declare_parameter<std::string>("input_topic", "/truck0/camera0");
        input_topic_2 = this->declare_parameter<std::string>("input_topic_2", "/truck0/camera1");

        output_topic_ = this->declare_parameter<std::string>("output_topic", "/cockpit_front_CAM");
        window_name_ = this->declare_parameter<std::string>("window_name", "Cockpit Front Camera");
        window_name_2 = this->declare_parameter<std::string>("window_name_2", "Cockpit Front Camera 2");

        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(output_topic_, 10);
        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            input_topic_, 10,
            std::bind(&FrontCamNode::onImage, this, std::placeholders::_1));
        subscription_2 = this->create_subscription<sensor_msgs::msg::Image>(
            input_topic_2, 10,
            std::bind(&FrontCamNode::onImage2, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Listening to %s, republishing to %s", input_topic_.c_str(), output_topic_.c_str());
    }

    ~FrontCamNode() override {
        try {
            cv::destroyWindow(window_name_);
            cv::destroyWindow(window_name_2);
        } catch (...) {
        }
    }

private:
    void onImage(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv_bridge::CvImageConstPtr bridge_ptr;
        try {
            bridge_ptr = cv_bridge::toCvShare(msg, "bgr8");
        } catch (const cv_bridge::Exception & e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        try {
            cv::imshow(window_name_, bridge_ptr->image);
            int key = cv::waitKey(1);
            if (key == 27) { // ESC
                cv::destroyWindow(window_name_);
            }
        } catch (const std::exception & e) {
            RCLCPP_WARN(this->get_logger(), "OpenCV display failed: %s", e.what());
        }

        // Republish original message
        publisher_->publish(*msg);
    }

    void onImage2(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv_bridge::CvImageConstPtr bridge_ptr;
        try {
            bridge_ptr = cv_bridge::toCvShare(msg, "bgr8");
        } catch (const cv_bridge::Exception & e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        try {
            cv::imshow(window_name_2, bridge_ptr->image);
            int key = cv::waitKey(1);
            if (key == 27) {
                cv::destroyWindow(window_name_2);
            }
        } catch (const std::exception & e) {
            RCLCPP_WARN(this->get_logger(), "OpenCV display failed (window2): %s", e.what());
        }
    }

    std::string input_topic_;
    std::string input_topic_2;
    std::string output_topic_;
    std::string window_name_;
    std::string window_name_2;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_2;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FrontCamNode>());
    rclcpp::shutdown();
    return 0;
}


