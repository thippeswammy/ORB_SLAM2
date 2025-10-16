/**
* This file is part of ORB-SLAM2.
*
* Copyright (C) 2014-2016 Raúl Mur-Artal <raulmur at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/raulmur/ORB_SLAM2>
*
* ORB-SLAM2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with ORB-SLAM2. If not, see <http://www.gnu.org/licenses/>.
*/


#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"
#include <opencv2/core/core.hpp>
#include "../../../include/System.h"

class StereoNode : public rclcpp::Node
{
public:
    StereoNode(ORB_SLAM2::System* pSLAM, const std::string& settings_file, bool do_rectify)
        : Node("orbslam2_stereo_node"), mpSLAM(pSLAM), do_rectify_(do_rectify)
    {
        if (do_rectify_)
        {
            cv::FileStorage fsSettings(settings_file, cv::FileStorage::READ);
            if (!fsSettings.isOpened())
            {
                RCLCPP_ERROR(this->get_logger(), "ERROR: Wrong path to settings");
                return;
            }

            cv::Mat K_l, K_r, P_l, P_r, R_l, R_r, D_l, D_r;
            fsSettings["LEFT.K"] >> K_l;
            fsSettings["RIGHT.K"] >> K_r;

            fsSettings["LEFT.P"] >> P_l;
            fsSettings["RIGHT.P"] >> P_r;

            fsSettings["LEFT.R"] >> R_l;
            fsSettings["RIGHT.R"] >> R_r;

            fsSettings["LEFT.D"] >> D_l;
            fsSettings["RIGHT.D"] >> D_r;

            int rows_l = fsSettings["LEFT.height"];
            int cols_l = fsSettings["LEFT.width"];
            int rows_r = fsSettings["RIGHT.height"];
            int cols_r = fsSettings["RIGHT.width"];

            if (K_l.empty() || K_r.empty() || P_l.empty() || P_r.empty() || R_l.empty() || R_r.empty() || D_l.empty() || D_r.empty() ||
                rows_l == 0 || rows_r == 0 || cols_l == 0 || cols_r == 0)
            {
                RCLCPP_ERROR(this->get_logger(), "ERROR: Calibration parameters to rectify stereo are missing!");
                return;
            }

            cv::initUndistortRectifyMap(K_l, D_l, R_l, P_l.rowRange(0, 3).colRange(0, 3), cv::Size(cols_l, rows_l), CV_32F, M1l_, M2l_);
            cv::initUndistortRectifyMap(K_r, D_r, R_r, P_r.rowRange(0, 3).colRange(0, 3), cv::Size(cols_r, rows_r), CV_32F, M1r_, M2r_);
        }

        left_sub_.subscribe(this, "/camera/left/image_raw");
        right_sub_.subscribe(this, "/camera/right/image_raw");

        sync_ = std::make_shared<message_filters::Synchronizer<sync_pol>>(sync_pol(10), left_sub_, right_sub_);
        sync_->registerCallback(std::bind(&StereoNode::GrabStereo, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    void GrabStereo(const sensor_msgs::msg::Image::SharedPtr& msgLeft, const sensor_msgs::msg::Image::SharedPtr& msgRight)
    {
        cv_bridge::CvImagePtr cv_ptrLeft;
        try
        {
            cv_ptrLeft = cv_bridge::toCvCopy(msgLeft, sensor_msgs::image_encodings::BGR8);
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        cv_bridge::CvImagePtr cv_ptrRight;
        try
        {
            cv_ptrRight = cv_bridge::toCvCopy(msgRight, sensor_msgs::image_encodings::BGR8);
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        if (do_rectify_)
        {
            cv::Mat imLeft, imRight;
            cv::remap(cv_ptrLeft->image, imLeft, M1l_, M2l_, cv::INTER_LINEAR);
            cv::remap(cv_ptrRight->image, imRight, M1r_, M2r_, cv::INTER_LINEAR);
            mpSLAM->TrackStereo(imLeft, imRight, cv_ptrLeft->header.stamp.sec);
        }
        else
        {
            mpSLAM->TrackStereo(cv_ptrLeft->image, cv_ptrRight->image, cv_ptrLeft->header.stamp.sec);
        }
    }

    ORB_SLAM2::System* mpSLAM;
    bool do_rectify_;
    cv::Mat M1l_, M2l_, M1r_, M2r_;
    message_filters::Subscriber<sensor_msgs::msg::Image> left_sub_;
    message_filters::Subscriber<sensor_msgs::msg::Image> right_sub_;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image> sync_pol;
    std::shared_ptr<message_filters::Synchronizer<sync_pol>> sync_;
};

int main(int argc, char** argv)
{
    if (argc != 4)
    {
        std::cerr << "Usage: ros2 run orbslam2_ros stereo_node path_to_vocabulary path_to_settings do_rectify" << std::endl;
        return 1;
    }

    rclcpp::init(argc, argv);

    bool do_rectify = std::string(argv[3]) == "true";

    ORB_SLAM2::System SLAM(argv[1], argv[2], ORB_SLAM2::System::STEREO, true);
    auto node = std::make_shared<StereoNode>(&SLAM, argv[2], do_rectify);
    rclcpp::spin(node);

    SLAM.Shutdown();
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");

    rclcpp::shutdown();
    return 0;
}
