#include "../include/solver.hpp"
#include <cmath>

namespace task
{   
    bool Solver::solve(const std::vector<cv::Point3f> & obj_points, const std::vector<cv::Point2f> & armor_points)
    {
        //  这个函数需要调用cv::solvePnP来解出平移向量和旋转向量
        cv::solvePnP(obj_points, armor_points, camera_matrix, distort_coeffs, r_vec, t_vec);//这两个未初始化的mat会由solvePnP调用tvec.create(3, 1, CV_64F)来自动初始化
        double x, y, z;
        x = t_vec.at<double>(0, 0);//获取x,y,z的平移量
        y = t_vec.at<double>(1, 0);
        z = t_vec.at<double>(2, 0);
        six_dofs.position = cv::Vec3d(x, y, z);//将平移向量存入six_dofs.position


        cv::Rodrigues(r_vec, r_mat);//将旋转向量转换为旋转矩阵存入rmat
        mat2euler(r_mat);


        return 1;
    }

    bool Solver::vec2mat(const cv::Mat & rvec)
    {   
        //  这个函数需要调用cv::Rodrigues来完成旋转向量到旋转矩阵的转换
        if(rvec.empty())
        {   
            std::cerr << "[Solver] R'Vector error!" << std::endl; 
            return 0;
        }


        cv::Rodrigues(rvec,r_mat);//将转换结果存入r_mat中


        return 1;
    }

    bool Solver::mat2euler(const cv::Mat & Rmat)
    {   
        //  这个函数需要选择旋转矩阵某些元素并利用反三角函数计算出三个欧拉角
        if(Rmat.empty())
        {
            std::cerr << "[Solver] R'Mat error" << std::endl;
            return 0;
        }
       // cv::Mat rmat;

        double roll, pitch, yaw;
        yaw = 0;
        pitch = 0;
        roll = 0;

        //这里缺少方位角的来源与处理
        double axis_x = Rmat.at<double>(0, 0);
        double axis_y = Rmat.at<double>(1, 0);
        double axis_z = Rmat.at<double>(2, 0);

        pitch = atan2(-axis_z,sqrt(axis_y*axis_y+axis_x*axis_x));
        if (sqrt(axis_y*axis_y+axis_x*axis_x)>1e-6)
        {
            yaw = atan2(axis_y,axis_x);

            roll = atan2(Rmat.at<double>(2,1),Rmat.at<double>(2,2));
        }else
        {
            yaw = atan2(-Rmat.at<double>(0,1),Rmat.at<double>(1,1));
            roll = 0;
        }




        six_dofs.euler = cv::Vec3d(yaw * RAD2DEG, pitch * RAD2DEG, roll * RAD2DEG);//将弧度转换为角度存入six_dofs.euler
        return 1;    
    }

    bool Solver::vec2euler()
    {
        if(r_vec.empty()) {
           std:: cout<<"[Solver] R'Vector error!"<<std::endl;
            return 0;
        }

        cv::Rodrigues(r_vec, r_mat);
        return  mat2euler(r_mat);

    }
}