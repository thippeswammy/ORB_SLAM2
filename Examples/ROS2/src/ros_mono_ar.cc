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
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include "../../../include/System.h"
#include "ViewerAR.h"

class MonoARNode : public rclcpp::Node
{
public:
    MonoARNode(ORB_SLAM2::System* pSLAM, ORB_SLAM2::ViewerAR* pViewerAR, const std::string& settings_file)
        : Node("orbslam2_mono_ar_node"), mpSLAM(pSLAM), mpViewerAR(pViewerAR)
    {
        cv::FileStorage fSettings(settings_file, cv::FileStorage::READ);
        bRGB_ = static_cast<bool>((int)fSettings["Camera.RGB"]);
        float fps = fSettings["Camera.fps"];
        mpViewerAR->SetFPS(fps);

        float fx = fSettings["Camera.fx"];
        float fy = fSettings["Camera.fy"];
        float cx = fSettings["Camera.cx"];
        float cy = fSettings["Camera.cy"];

        mpViewerAR->SetCameraCalibration(fx, fy, cx, cy);

        K_ = cv::Mat::eye(3, 3, CV_32F);
        K_.at<float>(0, 0) = fx;
        K_.at<float>(1, 1) = fy;
        K_.at<float>(0, 2) = cx;
        K_.at<float>(1, 2) = cy;

        DistCoef_ = cv::Mat::zeros(4, 1, CV_32F);
        DistCoef_.at<float>(0) = fSettings["Camera.k1"];
        DistCoef_.at<float>(1) = fSettings["Camera.k2"];
        DistCoef_.at<float>(2) = fSettings["Camera.p1"];
        DistCoef_.at<float>(3) = fSettings["Camera.p2"];
        const float k3 = fSettings["Camera.k3"];
        if (k3 != 0)
        {
            DistCoef_.resize(5);
            DistCoef_.at<float>(4) = k3;
        }

        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw", 10, std::bind(&MonoARNode::GrabImage, this, std::placeholders::_1));
    }

private:
    void GrabImage(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        cv_bridge::CvImagePtr cv_ptr;
        try
        {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }
        cv::Mat im = cv_ptr->image.clone();
        cv::Mat imu;
        cv::Mat Tcw = mpSLAM->TrackMonocular(cv_ptr->image, cv_ptr->header.stamp.sec);
        int state = mpSLAM->GetTrackingState();
        std::vector<ORB_SLAM2::MapPoint*> vMPs = mpSLAM->GetTrackedMapPoints();
        std::vector<cv::KeyPoint> vKeys = mpSLAM->GetTrackedKeyPointsUn();

        cv::undistort(im, imu, K_, DistCoef_);

        if (bRGB_)
            mpViewerAR->SetImagePose(imu, Tcw, state, vKeys, vMPs);
        else
        {
            cv::cvtColor(imu, imu, cv::COLOR_RGB2BGR);
            mpViewerAR->SetImagePose(imu, Tcw, state, vKeys, vMPs);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    ORB_SLAM2::System* mpSLAM;
    ORB_SLAM2::ViewerAR* mpViewerAR;
    bool bRGB_;
    cv::Mat K_;
    cv::Mat DistCoef_;
};

int main(int argc, char** argv)
{
    if (argc != 3)
    {
        std::cerr << "Usage: ros2 run orbslam2_ros mono_ar_node path_to_vocabulary path_to_settings" << std::endl;
        return 1;
    }

    rclcpp::init(argc, argv);

    ORB_SLAM2::System SLAM(argv[1], argv[2], ORB_SLAM2::System::MONOCULAR, false);
    ORB_SLAM2::ViewerAR viewerAR;
    auto node = std::make_shared<MonoARNode>(&SLAM, &viewerAR, argv[2]);

    viewerAR.SetSLAM(&SLAM);

    std::thread tViewer(&ORB_SLAM2::ViewerAR::Run, &viewerAR);

    rclcpp::spin(node);

    SLAM.Shutdown();
    viewerAR.RequestFinish();
    tViewer.join();

    rclcpp::shutdown();
    return 0;
}
