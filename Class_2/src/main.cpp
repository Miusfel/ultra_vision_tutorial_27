#include "../include/armor.hpp"
#include "../include/detector.hpp"
#include "../include/img_tools.hpp"
#include "../include/solver.hpp"
#include "../include/kalman.hpp"

int main()
{
    //  以下同Class_1(Detector、Solver)
    cv::Mat img;
    //img = cv::imread("vision/picture.jpg");
    cv::VideoCapture cap("vision/position.mov");

    while(true)
    {
        cap >> img;
        if(!img.empty())
        {

            task::Detector detector;
    
            std::vector<task::Armor> armors;

            armors = detector.detect(img);
            if(!armors.empty())
            {
                auto armor = armors.front();

                task::Solver solver;
                solver.solve(armor.points);

                task::SixDofs six_dofs = solver.get6dof();
                tools::draw_armor(img, armor.points);
            }
            cv::resize(img, img, cv::Size(0, 0), 0.7, 0.7);
            cv::imshow("Result", img);

        }else{
            break;
        }
        

        //  卡尔曼滤波部分

        if(cv::waitKey(17) == 'q')break;
    }

    
    return 0;
}