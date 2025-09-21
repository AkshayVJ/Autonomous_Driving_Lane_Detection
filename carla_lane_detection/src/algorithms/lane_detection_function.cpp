#include "carla_lane_detection/lane_detection_function.hpp"
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>

void Lane_Detection::image_pre_processing(const sensor_msgs::msg::Image::SharedPtr msg, rclcpp::Logger logger)
{
    try
    {
        // Convert ROS image message to OpenCV image
        cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        frame = cv_ptr->image;

        // Convert the image to grayscale
        cv::cvtColor(frame, gray_image, cv::COLOR_BGR2GRAY);


        // Apply GaussianBlur to reduce noise and improve edge detection
        cv::GaussianBlur(gray_image, blurred_image, cv::Size(5, 5), 1.5);

 
        // Display the grayscale image in an OpenCV window
        //cv::imshow("Camera Image", frame);
        //cv::imshow("Gray Image", gray_image);
        //cv::imshow("Blurred Image", blurred_image);
        //cv::waitKey(1);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(logger, "cv_bridge exception: %s", e.what());
    }
}


void Lane_Detection::image_masking()
{

    // Define the points of the triangular ROI
        int width = blurred_image.cols;
        int height = blurred_image.rows;
        //std::cout<<"width: "<<width<<","<<"height: "<<height<<std::endl;

        // Create a mask of the same size as the edge-detected image
        mask = cv::Mat::zeros(blurred_image.size(), blurred_image.type());


        std::vector<cv::Point> roi_points = {
        cv::Point(0, height),  // point 1
        cv::Point(0, 6*(height/8)-48),  // point 2
        cv::Point((width/8), 5*(height / 8)),  // point 3
        cv::Point(5*(width/8), 5*(height / 8)),  // point 4
        cv::Point(7*(width/8), 7*(height/8)+48),  // point 5
        cv::Point(7*(width/8), height)   // point 6
        };

        std::vector<std::vector<cv::Point>> contours = { roi_points };

        // Perform Canny edge detection
        cv::Canny(blurred_image, canny_edges, lower_threshold, upper_threshold);

        // Fill the triangle region on the mask with white (255)
        cv::fillPoly(mask, contours, cv::Scalar(255));

        // Apply the mask to the edge-detected image
        cv::bitwise_and(canny_edges, mask, masked_edges);
        //cv::imshow("Masked Image", masked_edges);
        //cv::waitKey(1);

}

void  Lane_Detection::detect_lines()
{
    // Perform Standard Hough Line Transform
    double rho = 1;                 // distance resolution in pixels
    double theta = CV_PI / 180;     // angle resolution in radians (1 degree)
    int threshold = 100;             // minimum number of votes to be considered a line
    double minLineLength = 100;      // minimum line length
    double maxLineGap = 50;        // maximum gap between line segments
    std::vector<cv::Vec4f> lines;

    //Probabilistic Hough Transform
    cv::HoughLinesP(masked_edges, lines, rho, theta, threshold, minLineLength, maxLineGap ); 
   

    // Draw the lines
    for (size_t i = 0; i < lines.size(); i++) {

        

        cv::Vec4i l = lines[i];

        if(l[2] - l[0] !=0){
            slope = (l[3] - l[1]) / (l[2] - l[0]);
        }
        else{
            slope=0;
        }


        std::cout<<"Line no: "<<i<<","<<"X1: "<<l[0]<<","<<"Y1: "<<l[1]<<","<<"X2: "<<l[2]<<","<<"Y2: "<<l[3]<<" slope:"<<slope<<std::endl;
        if(slope > 0 )
        {
            cv::line(frame, cv::Point(l[0], l[1]), cv::Point(l[2], l[3]),cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
        }
        else if(slope < 0 )
        {
            cv::line(frame, cv::Point(l[0], l[1]), cv::Point(l[2], l[3]),cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        }
        //else{
            //cv::line(frame, cv::Point(l[0], l[1]), cv::Point(l[2], l[3]),cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
        //}

    }

    // Save and display result
    cv::imshow("Detected Lines", frame);
    cv::waitKey(1);
}
