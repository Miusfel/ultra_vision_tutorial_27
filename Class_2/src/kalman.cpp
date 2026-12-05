#include "../include/kalman.hpp"

namespace task
{

Kalman::Kalman(double dt, double q, double r, double p0)
    : dt_(dt), q_(q), r_(r), p0_(p0)
{
    F_ = cv::Matx22d(1.0, dt_, 0.0, 1.0);
    I_ = cv::Matx22d::eye();
    Q_ = cv::Matx22d::zeros();
    P_ = cv::Matx22d::zeros();
    x_ = cv::Vec2d(0.0, 0.0);
}

void Kalman::reset_covariance()
{
    // 位置：给一个"很不确定"的先验；速度：完全不知道
    P_ = cv::Matx22d(p0_ * p0_, 0.0, 0.0, 100.0);
    // 过程噪声：连续白噪声加速度模型
    Q_ = cv::Matx22d(q_ * dt_ * dt_ * dt_ / 3.0, q_ * dt_ * dt_ / 2.0,
                     q_ * dt_ * dt_ / 2.0, q_ * dt_);
}

void Kalman::init(double z)
{
    x_ = cv::Vec2d(z, 0.0);
    reset_covariance();
    inited_ = true;
    frames_ = 0;
    y_ = 0.0;
    nis_ = 0.0;
}

void Kalman::predict()
{
    predict(dt_);
}

void Kalman::predict(double dt)
{
    if (!inited_)
        return;

    const double dt2 = dt * dt;
    F_ = cv::Matx22d(1.0, dt, 0.0, 1.0);
    Q_ = cv::Matx22d(q_ * dt2 * dt / 3.0, q_ * dt2 / 2.0,
                     q_ * dt2 / 2.0, q_ * dt);

    // 状态外推
    x_ = F_ * x_;
    // 协方差传播
    P_ = F_ * P_ * F_.t() + Q_;
}

double Kalman::nisOf(double z) const
{
    if (!inited_)
        return 0.0;
    const double S = P_(0, 0) + r_;
    const double y = z - x_(0);
    return y * y / S;
}

bool Kalman::accept(double z, double gate) const
{
    if (!inited_)
        return true;
    // 两道门：1) 归一化新息 NIS 不超限；2) 偏差不超过 max_gap 米
    return nisOf(z) <= gate && std::fabs(z - x_(0)) <= max_gap_;
}

void Kalman::update(double z)
{
    if (!inited_) {
        init(z);
        return;
    }

    // H = [1 0]，所以 H P H^T 就是 P00
    const double S = P_(0, 0) + r_;
    const double y = z - x_(0);

    const double k0 = P_(0, 0) / S;
    const double k1 = P_(1, 0) / S;

    const double p00 = P_(0, 0), p01 = P_(0, 1);
    const double p10 = P_(1, 0), p11 = P_(1, 1);

    x_(0) += k0 * y;
    x_(1) += k1 * y;

    // P = (I - K H) P
    P_(0, 0) = (1.0 - k0) * p00;
    P_(0, 1) = (1.0 - k0) * p01;
    P_(1, 0) = p10 - k1 * p00;
    P_(1, 1) = p11 - k1 * p01;

    y_ = y;
    nis_ = y * y / S;
    frames_++;
}

}  // namespace task
