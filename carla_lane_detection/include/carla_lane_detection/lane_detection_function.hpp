#ifndef CARLA_VISION_PKG_LANE_DETECTION_HPP_
#define CARLA_VISION_PKG_LANE_DETECTION_HPP_

#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>


class Lane_Detection{

public:

cv_bridge::CvImagePtr cv_ptr;
cv::Mat frame;
cv::Mat gray_image;
cv::Mat blurred_image;
cv::Mat canny_edges;
double lower_threshold=50;
double upper_threshold=150;
int width;
int height;
cv::Mat mask;
cv::Mat masked_edges;
cv::Mat masked_gray_edges;
double slope;


void image_pre_processing(const sensor_msgs::msg::Image::SharedPtr msg, rclcpp::Logger logger);

void image_masking();

void detect_lines();

};

extern Lane_Detection ld;

#endif