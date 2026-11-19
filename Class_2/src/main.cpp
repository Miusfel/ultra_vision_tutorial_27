#include "../include/armor.hpp"
#include "../include/detector.hpp"
#include "../include/img_tools.hpp"
#include "../include/solver.hpp"
#include "../include/kalman.hpp"

int main()
{
    //  以下同Class_1(Detector、Solver)
    cv::Mat img;
    img = cv::imread("vision/picture.jpg");

    task::Detector detector;
    
    std::vector<task::Armor> armors;

    armors = detector.detect(img);

    //  卡尔曼滤波部分

    cv::resize(img, img, cv::Size(0, 0), 0.5, 0.5);
    cv::imshow("Result", img);

    cv::waitKey(0);
    return 0;
}