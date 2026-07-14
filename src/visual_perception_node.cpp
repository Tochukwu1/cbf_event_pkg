/******************************************************************************
 * @file    visual_perception_node.cpp (For 3D Obstacle Perception)
 * @brief   ROS 2 node for detecting colored objects and extracting 3D coordinates.
 *          Subscribes to RGB, Depth, and Camera Info, and publishes to /detected_obstacles.
 ******************************************************************************/

#include <iostream>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#include "cbf_event_pkg/msg/obstacle.hpp"
#include "cbf_event_pkg/msg/obstacle_array.hpp"

#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include "cv_bridge/cv_bridge.h"

using namespace cv;
using namespace std;

class ObjectDetection : public rclcpp::Node
{
public:
    ObjectDetection() 
    : Node("visual_perception_node"), iArea(0.0), posX(-1), posY(-1), TB4_USED(false)
    {
        // Camera subscribers

        // RGB Image Subscriber
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/color/image_raw", 10, std::bind(&ObjectDetection::camera_image_callback, this, std::placeholders::_1));

        // Aligned Depth Image Subscriber (for 3D projection)
        depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/aligned_depth_to_color/image_raw", 10, std::bind(&ObjectDetection::depth_callback, this, std::placeholders::_1));
            
        // Camera Info Subscriber (for intrinsics)
        info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera_info", 10, std::bind(&ObjectDetection::camera_info_callback, this, std::placeholders::_1));

        // Obstacle publisher (Feeds the local CBF Node)
        obstacle_pub_ = this->create_publisher<cbf_event_pkg::msg::ObstacleArray>("/detected_obstacles", 10);

        // Timer at 20 Hz
        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&ObjectDetection::timer_callback, this));

        // // Default HSV thresholds for a green object
        // iLowH = 53; iHighH = 90;
        // iLowS = 140; iHighS = 255;
        // iLowV = 0;  iHighV = 255;

        // Default HSV thresholds for a blue object
        iLowH = 100;
        iHighH = 130;
        iLowS = 120;
        iHighS = 255;
        iLowV = 50;
        iHighV = 255;

        this->declare_parameter<bool>("TB4_USED", false);
        TB4_USED = this->get_parameter("TB4_USED").as_bool();

        createTrackbars();
        RCLCPP_INFO(this->get_logger(), "Perception Node Initialized. Waiting for camera feeds....");
    }

private:
    // Initialize subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Publisher<cbf_event_pkg::msg::ObstacleArray>::SharedPtr obstacle_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    
    // HSV Variables
    int iLowH, iHighH, iLowS, iHighS, iLowV, iHighV;

    // Variables for image processing
    sensor_msgs::msg::Image::SharedPtr cur_image_;
    cv::Mat current_depth_image_;
    cv::Mat imgOriginal, imgHSV, imgThreshold;

    // For video recording 
    cv::VideoWriter video_writer_;
    bool recording_initialized_ = false;
    
    // Variables for detected object
    cv::Moments oMoments;
    double dM01, dM10;
    float dArea, iArea;
    float posX, posY;

    // The minArea threshold based on the expected size of the detected object
    // const float minArea = 500.0;
    const float minArea = 3000.0;

    // Camera Intrinsics
    float fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    bool intrinsics_set_ = false;
    
    // Variable to switch from Turtlebot to Holonomic
    bool TB4_USED;

    // Callback for image processing
    void camera_image_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        cur_image_ = msg;
    }

    // Callback for depth processing
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try 
        {
            current_depth_image_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1)->image;
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Depth cv_bridge exception: %s", e.what());
        }
    }

    // Callback for accessing camera intrinsic parameters
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        // Extract camera intrinsic parameters (fx, fy, cx, cy) from the CameraInfo message
        if (!intrinsics_set_)
        {
            fx = msg->k[0];
            cx = msg->k[2];
            fy = msg->k[4];
            cy = msg->k[5];
            intrinsics_set_ = true;
            RCLCPP_INFO(this->get_logger(), "Intrinsics acquired: fx:%.1f fy:%.1f cx:%.1f cy:%.1f", fx, fy, cx, cy);
        }
    }

    // Main timer callback to spin the process
    void timer_callback()
    {
        if (!cur_image_ || !intrinsics_set_) return;  // Return if no input image stream

        process_image(cur_image_);
        publish_obstacle_data();
        show_opencv_image();
    }
    
    // Function to process the image and perform object detection
    void process_image(const sensor_msgs::msg::Image::SharedPtr image_msg)
    {
        try {
            // Convert ROS image to OpenCV
            imgOriginal = cv_bridge::toCvCopy(image_msg, "bgr8")->image;

            // Converting the image from BGR to HSV for cleaner detections
            cv::cvtColor(imgOriginal, imgHSV, cv::COLOR_BGR2HSV);
            cv::inRange(imgHSV, cv::Scalar(iLowH, iLowS, iLowV), cv::Scalar(iHighH, iHighS, iHighV), imgThreshold);

            // Thresholding the image
            cv::Mat element = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5,5));
            cv::erode(imgThreshold, imgThreshold, element);
            cv::dilate(imgThreshold, imgThreshold, element);

            // Compute moments
            oMoments = cv::moments(imgThreshold);
            dM01 = oMoments.m01;
            dM10 = oMoments.m10;
            dArea = oMoments.m00;
            
            // Compute the centroid of the detection
            if (dArea > minArea) 
            {
                posX = static_cast<float>(dM10 / dArea);
                posY = static_cast<float>(dM01 / dArea);
                
                // Set Initial Detection Area
                if (iArea == 0.0) iArea = dArea;
            } 
            else
            {
                posX = -1;
                posY = -1;
            }
        } 
        catch (const std::exception &e) 
        {
            RCLCPP_ERROR(this->get_logger(), "RGB cv_bridge exception: %s", e.what());
        }
    }

   void publish_obstacle_data()
    {
        if (posX >= 0 && posY >= 0 && !current_depth_image_.empty())
        {
            int u = std::clamp(static_cast<int>(posX), 0, current_depth_image_.cols - 1);
            int v = std::clamp(static_cast<int>(posY), 0, current_depth_image_.rows - 1);
            uint16_t depth_mm = current_depth_image_.at<uint16_t>(v, u);
            double Z = depth_mm / 1000.0;

            if (Z > 0.1 && Z < 3.0)
            {
                //  Box Dimensions (Adjusted to match the physical carton acting as obstacle) 
                const double BOX_WIDTH = 0.40;  // e.g., 40cm wide
                const double BOX_DEPTH = 0.30;  // e.g., 30cm deep
                // 

                // 1. Position calculations for the front face of the box (where the paper is)
                double X = (u - cx) * Z / fx;
                double Y = (v - cy) * Z / fy;

                // 2. Shift the center of the obstacle from the front face to the middle of the box
                double center_Z = Z + (BOX_DEPTH / 2.0); 

                // Map camera coordinates (Z forward, X right) to robot local frame (X forward, Y left)
                double obs_x_robot = center_Z;
                double obs_y_robot = -X;

                // 3. Create a safe radius that encompasses the entire box
                // Using half the box diagonal guarantees the corners are inside the CBF boundary
                double box_corner_radius = std::sqrt(std::pow(BOX_WIDTH / 2.0, 2) + std::pow(BOX_DEPTH / 2.0, 2));

                // Add a 5cm safety buffer to the box radius to account for depth sensor noise
                double safe_radius = box_corner_radius + 0.05; 
                safe_radius = std::clamp(safe_radius, 0.1, 1.5); 

                // 4. Populate and publish the obstacle message
                cbf_event_pkg::msg::Obstacle obs_msg;
                obs_msg.x = obs_x_robot;
                obs_msg.y = obs_y_robot;
                obs_msg.radius = safe_radius;

                cbf_event_pkg::msg::ObstacleArray array_msg;
                array_msg.header.stamp = this->now();
                array_msg.header.frame_id = "base_link";
                array_msg.obstacles.push_back(obs_msg);

                obstacle_pub_->publish(array_msg);

                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                                    "Published Box Obstacle -> X: %.2f, Y: %.2f, R: %.2f m", 
                                    obs_x_robot, obs_y_robot, safe_radius);
            }
        }
    }

    // Function to show the opencv image
    void show_opencv_image()
    {
        // Draw detection
        if (posX >= 0 && posY >= 0)
        {
            cv::circle(imgOriginal,
                    cv::Point(static_cast<int>(posX), static_cast<int>(posY)),
                    5,
                    cv::Scalar(0,0,255),
                    -1);

            if (!current_depth_image_.empty())
            {
                int u = std::clamp(static_cast<int>(posX), 0, current_depth_image_.cols - 1);
                int v = std::clamp(static_cast<int>(posY), 0, current_depth_image_.rows - 1);

                double Z = current_depth_image_.at<uint16_t>(v,u) / 1000.0;

                std::string depth_text = "Dist: " + std::to_string(Z).substr(0,4) + "m";

                cv::putText(imgOriginal,
                            depth_text,
                            cv::Point(posX+10,posY-10),
                            cv::FONT_HERSHEY_SIMPLEX,
                            0.5,
                            cv::Scalar(0,255,0),
                            2);
            }
        }


        // Initialize video writer once
        if (!recording_initialized_)
        {
            int width = imgOriginal.cols;
            int height = imgOriginal.rows;

            video_writer_.open("/home/hen/tochi_rosbags/object_detection_record.mp4",
                cv::VideoWriter::fourcc('m','p','4','v'),
                20.0,
                cv::Size(width,height)
            );

            if (!video_writer_.isOpened())
            {
                RCLCPP_ERROR(this->get_logger(),
                            "Could not open video writer!");
            }
            else
            {
                RCLCPP_INFO(this->get_logger(),
                            "Recording started: object_detection_record.mp4");
            }

            recording_initialized_ = true;
        }


        // Save frame
        if (video_writer_.isOpened())
        {
            video_writer_.write(imgOriginal);
        }


        cv::imshow("Object Detection", imgOriginal);


        if (cv::waitKey(30) == 27)
        {
            video_writer_.release();

            RCLCPP_INFO(this->get_logger(),
                        "Recording saved.");

            rclcpp::shutdown();
        }
    }

    // Function to create color trackbars to get the HSV value of the specific color
    void createTrackbars()
    {
        cv::namedWindow("Controls", cv::WINDOW_NORMAL);
        cv::createTrackbar("LowH", "Controls", &iLowH, 180);
        cv::createTrackbar("HighH", "Controls", &iHighH, 180);
        cv::createTrackbar("LowS", "Controls", &iLowS, 255);
        cv::createTrackbar("HighS", "Controls", &iHighS, 255);
        cv::createTrackbar("LowV", "Controls", &iLowV, 255);
        cv::createTrackbar("HighV", "Controls", &iHighV, 255);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto object_detection_node = std::make_shared<ObjectDetection>();
    rclcpp::spin(object_detection_node);
    rclcpp::shutdown();
    return 0;
}