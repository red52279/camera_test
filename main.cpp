#include <opencv4/opencv2/opencv.hpp>
#include "camera_driver.h"

const std::string project_root_path = "/home/shm/Desktop/camera_test";

const std::string camera_init_path = project_root_path + "/include/camera_driver/camera_init/HIKcamera_GIGE.yaml";

int main(int argc, char *argv[]) {

    Camera cam(camera_init_path);

    cv::Mat img;
    while (cam.isOpened()) {
        cam.getFrame(img);
        if (img.empty()) continue;
        cv::resize(img, img, cv::Size(720, 560));
        cv::imshow("cam", img);
        cv::waitKey(1);
    }

    return 0;
}

