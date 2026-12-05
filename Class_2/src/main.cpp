#include <cstdio>
#include <deque>
#include <string>
#include <vector>

#include "../include/armor.hpp"
#include "../include/detector.hpp"
#include "../include/img_tools.hpp"
#include "../include/kalman.hpp"
#include "../include/solver.hpp"

namespace
{

const int   MAX_HISTORY = 240;     // 曲线上最多保留多少帧
const double RESET_GAP  = 0.30;    // 丢帧超过这么多秒就重置滤波器
const double PREDICT_AHEAD = 0.10; // 预测框往前看多少秒（可用 argv[7] 覆盖）

void draw_history(cv::Mat & img, const std::deque<double> & zs,
                  const std::deque<double> & xs, const std::deque<char> & valid)
{
    const int w = 340, h = 150;
    const cv::Rect roi(img.cols - w - 16, img.rows - h - 16, w, h);
    cv::Mat panel = img(roi);
    panel.setTo(cv::Scalar(24, 24, 24));

    if (zs.size() < 2)
        return;

    double lo = 1e9, hi = -1e9;
    for (double v : zs) { lo = std::min(lo, v); hi = std::max(hi, v); }
    for (double v : xs) { lo = std::min(lo, v); hi = std::max(hi, v); }
    const double span = std::max(hi - lo, 1e-3);
    lo -= span * 0.15;
    hi += span * 0.15;
    auto to_pt = [&](size_t i, double v) {
        const double px = 8 + (w - 16) * double(i) / double(std::max<size_t>(zs.size() - 1, 1));
        const double py = (h - 14) - (h - 28) * (v - lo) / (hi - lo);
        return cv::Point(int(px), int(py));
    };

    // 观测：蓝点（丢帧处不画）
    for (size_t i = 0; i < zs.size(); ++i) {
        if (!valid[i])
            continue;
        cv::circle(panel, to_pt(i, zs[i]), 2, cv::Scalar(196, 114, 68), -1);
    }
    // 估计：绿线（丢帧段落用红色虚线感：画成点）
    for (size_t i = 1; i < xs.size(); ++i) {
        cv::line(panel, to_pt(i - 1, xs[i - 1]), to_pt(i, xs[i]),
                 cv::Scalar(80, 176, 0), 2);
    }
    cv::putText(panel, "z: measurement   x^: kalman", {10, 16},
                cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(170, 170, 170), 1);
}

}  // namespace

int main(int argc, char ** argv)
{
    const std::string input  = argc > 1 ? argv[1] : "vision/position.mov";
    const bool show = std::getenv("DISPLAY") != nullptr;
    const double q_arg = argc > 4 ? std::atof(argv[4]) : 8.0;
    const double r_arg = argc > 5 ? std::atof(argv[5]) : 6.0e-3;
    const double gap_arg = argc > 6 ? std::atof(argv[6]) : 0.35;
    const double tau = argc > 7 ? std::atof(argv[7]) : PREDICT_AHEAD;

    cv::VideoCapture cap(input);
    if (!cap.isOpened()) {
        std::printf("cannot open %s\n", input.c_str());
        return 1;
    }

    const double fps = cap.get(cv::CAP_PROP_FPS) > 1 ? cap.get(cv::CAP_PROP_FPS) : 30.0;
    const int width = int(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int height = int(cap.get(cv::CAP_PROP_FRAME_HEIGHT));

    task::Detector detector;
    task::Solver solver;
    // q: 加速度噪声密度；r: 观测方差 (0.05 m)^2
    task::Kalman kf(1.0 / fps, q_arg, r_arg, 5.0);
    kf.setMaxGap(gap_arg);

    std::deque<double> zs, xs;
    std::deque<char> valid;

    cv::Mat last_rvec, last_tvec;   // 最近一次被接受的位姿，用来画预测框
    int frame = 0, detected = 0, coasted = 0, rejected = 0, resets = 0;
    int last_seen = -10000, reject_streak = 0;
    while (true) {
        cv::Mat img;
        cap >> img;
        if (img.empty())
            break;

        auto armors = detector.detect(img);
        const bool ok = !armors.empty();
        double z = 0.0;
        if (ok) {
            auto armor = armors.front();
            solver.solve(armor.points);
            auto six_dofs = solver.get6dof();
            z = six_dofs.position[0];   // 相机坐标系下的横向位置
            tools::draw_armor(img, armor.points);
            detected++;
        }

        // ---------------- 卡尔曼滤波部分 ----------------
        bool used = false;
        if (!kf.inited()) {
            if (ok) { kf.init(z); used = true; }
        } else {
            kf.predict();                       // 每帧都先预测
            if (ok && kf.accept(z)) {
                kf.update(z);                   // 观测通过门限：修正
                last_rvec = solver.getRvec().clone();
                last_tvec = solver.getTvec().clone();
                last_seen = frame;
                reject_streak = 0;
                used = true;
            } else if (ok) {
                rejected++;                     // 被当成离群值丢掉
                reject_streak++;
                if (reject_streak >= 5) {       // 连续 5 帧都对不上：认为是"场景跳变"
                    kf.reset();                 // 清空，等下一帧重新初始化
                    reject_streak = 0;
                    resets++;
                } else {
                    kf.coast();
                }
            } else {
                kf.coast();                     // 丢帧：只预测，不修正
                coasted++;
                if ((frame - last_seen) / fps > RESET_GAP) {
                    kf.reset();                 // 断太久：重置，等下一次观测
                    resets++;
                }
            }
        }

        // ---------------- 可视化 ----------------
        if (kf.inited() && used) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "z   = %+7.3f m", z);
            tools::draw_text(img, buf, {16, 40}, 0.6);
            std::snprintf(buf, sizeof(buf), "x^  = %+7.3f m", kf.position());
            tools::draw_text(img, buf, {16, 68}, 0.6, cv::Scalar(80, 220, 80));
            std::snprintf(buf, sizeof(buf), "v^  = %+7.3f m/s", kf.velocity());
            tools::draw_text(img, buf, {16, 96}, 0.6, cv::Scalar(80, 220, 80));
            std::snprintf(buf, sizeof(buf), "+-  = %5.3f m", kf.sigmaP());
            tools::draw_text(img, buf, {16, 124}, 0.55, cv::Scalar(200, 200, 200));
            std::snprintf(buf, sizeof(buf), "NIS = %5.1f", kf.nis());
            tools::draw_text(img, buf, {16, 152}, 0.55,
                             kf.nis() > 5.99 ? cv::Scalar(60, 60, 255) : cv::Scalar(200, 200, 200));
        }

        // 预测框：虚线画在"tau 秒后"的位置，和实线观测框对照
        if (kf.inited() && !last_tvec.empty() && tau > 0.0) {   // tau<=0 可关掉预测框
            char lbuf[32];
            std::snprintf(lbuf, sizeof(lbuf), "pred +%.0f ms", tau * 1000.0);
            kf.drawPrediction(img, last_rvec, last_tvec, tau, task::camera_matrix,
                             task::distort_coeffs, task::object_points,
                             cv::Scalar(0, 255, 255), lbuf);
        }

        if (!kf.inited())
            tools::draw_text(img, "track lost", {16, 40}, 0.7, cv::Scalar(80, 80, 255));

        if (kf.inited()) {
            zs.push_back(ok ? z : (zs.empty() ? 0.0 : zs.back()));
            xs.push_back(kf.position());
            valid.push_back(ok ? 1 : 0);
            if (int(zs.size()) > MAX_HISTORY) { zs.pop_front(); xs.pop_front(); valid.pop_front(); }
            draw_history(img, zs, xs, valid);
        }

        if (show) {
            cv::Mat view = img.clone();
            cv::resize(view, view, cv::Size(0, 0), 0.7, 0.7);
            cv::imshow("Result", view);
            if (cv::waitKey(0) == 'q')
                break;
        }
        frame++;
    }

    return 0;
}
