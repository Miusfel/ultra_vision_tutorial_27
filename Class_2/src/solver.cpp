#include "../include/solver.hpp"
#include <cmath>

namespace task
{   
    bool Solver::solve( const std::vector<cv::Point2f> & armor_points, 
                        const std::vector<cv::Point3f> & obj_points)
    {
        cv::solvePnP(obj_points, armor_points, camera_matrix, distort_coeffs, r_vec, t_vec);
        double x, y, z;
        x = t_vec.at<double>(0, 0);
        y = t_vec.at<double>(1, 0);
        z = t_vec.at<double>(2, 0);
        six_dofs.position = cv::Vec3d(x, y, z);
        bool euler_ok = Solver::vec2euler();
        return 1;
    }

    bool Solver::vec2mat(const cv::Mat & rvec)
    {   
        if(rvec.empty())
        {   
            std::cerr << "[Solver] R'Vector error!" << std::endl; 
            return 0;
        }

        cv::Rodrigues(rvec, r_mat);
        return 1;
    }

    bool Solver::mat2euler(const cv::Mat & Rmat)
    {
        if(Rmat.empty())
        {
            std::cerr << "[Solver] R'Mat error" << std::endl;
            return 0;
        }
        cv::Mat rmat;
        if(Rmat.type() != CV_64F)
        {   
            Rmat.convertTo(rmat, CV_64F);
        }else{
            rmat = Rmat;
        }

        double roll, pitch, yaw;
        roll = std::atan2(rmat.at<double>(2, 1), rmat.at<double>(2, 2));    
        pitch = std::asin(-rmat.at<double>(2, 0));                         
        yaw = std::atan2(rmat.at<double>(1, 0), rmat.at<double>(0, 0)); 
        six_dofs.euler = cv::Vec3d(yaw * RAD2DEG, pitch * RAD2DEG, roll * RAD2DEG);
        return 1;    
    }

    bool Solver::vec2euler()
    {
        bool vec2mat_ok = Solver::vec2mat(r_vec);
        bool mat2euler_ok = Solver::mat2euler(r_mat);
        bool ok = (vec2mat_ok == mat2euler_ok == 1) ? 1:0;
        return ok;
    }
}