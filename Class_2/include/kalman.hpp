#ifndef KALMAN_HPP
#define KALMAN_HPP

#include <cmath>
#include <vector>
#include <opencv2/opencv.hpp>

namespace task
{

// 一维横向运动的卡尔曼滤波器
//   状态  x = [ p , v ]^T   （横向位置 / 横向速度，单位 m、m/s）
//   观测  z = p              （PnP 解算出的横向位置）
// 预测：x = F x , P = F P F^T + Q
// 修正：y = z - H x , S = H P H^T + R , K = P H^T S^-1 , x += K y , P = (I - K H) P
class Kalman
{
public:
    // dt: 时间步长(s)；q: 加速度噪声密度(m^2/s^3)；r: 观测噪声方差(m^2)
    explicit Kalman(double dt = 0.0342, double q = 8.0, double r = 6.0e-3, double p0 = 4.0);

    void init(double z);                       // 用第一帧观测初始化状态
    void predict();                            // 按 dt_ 预测一步
    void predict(double dt);                   // 按实际帧间隔预测（丢帧时 dt 变大）
    void update(double z);                     // 用观测修正
    bool accept(double z, double gate = 5.99) const;  // 这次观测像不像离群值
    double nisOf(double z) const;              // 不改状态地预判 NIS
    void coast() { frames_++; }                // 丢帧：只计数，不做修正
    void reset() { inited_ = false; }          // 断太久：清空，等下一次观测重新初始化

    bool inited() const { return inited_; }
    double position() const { return x_(0); }
    double velocity() const { return x_(1); }
    double sigmaP() const { return std::sqrt(P_(0, 0)); }
    double sigmaV() const { return std::sqrt(P_(1, 1)); }
    double innovation() const { return y_; }
    double nis() const { return nis_; }
    long long frames() const { return frames_; }

    // tau 秒后的预测位置（不改状态，用于外推 / 画预测框）
    double predictPosition(double tau) const { return inited_ ? x_(0) + x_(1) * tau : x_(0); }
    
    void drawPrediction(cv::Mat & img, const cv::Mat & rvec, const cv::Mat & tvec, double tau,
                        const cv::Mat & K, const cv::Mat & D,
                        const std::vector<cv::Point3f> & object_points,
                        const cv::Scalar & color = cv::Scalar(255, 255, 0),
                        const std::string & label = "pred") const;

    void setQR(double q, double r) { q_ = q; r_ = r; }
    void setMaxGap(double g) { max_gap_ = g; }
    double q() const { return q_; }
    double r() const { return r_; }

private:
    void reset_covariance();

    double dt_, q_, r_, p0_;
    double max_gap_ = 0.30;  // 观测与预测差超过这么多米，就当离群值
    cv::Matx22d F_, Q_, P_, I_;
    cv::Vec2d x_;
    bool inited_ = false;
    double y_ = 0.0;     // 新息：本次观测比预测多说了多少
    double nis_ = 0.0;   // 新息归一化分数，用来判断模型是否还成立
    long long frames_ = 0;
};

}  // namespace task

#endif
