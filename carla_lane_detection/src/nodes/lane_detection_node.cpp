#include "carla_lane_detection/lane_detection_function.hpp"

#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>

class ImageSubscriberNode : public rclcpp::Node
{
public:

    Lane_Detection ld;

    ImageSubscriberNode() : Node("image_subscriber_node")
    {
        image_subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/carla/hero/rgb_front/image", 10, std::bind(&ImageSubscriberNode::image_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Image Subscriber Node has been started.");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        ld.image_pre_processing(msg, this->get_logger());
        ld.image_masking();
        ld.detect_lines();
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscriber_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImageSubscriberNode>());
    rclcpp::shutdown();
    return 0;
}


