#ifndef IMG_TOOLS_HPP
#define IMG_TOOLS_HPP

#include <opencv2/opencv.hpp>

namespace tools
{
    inline void draw_armor(cv::Mat & bgr_img, const std::vector<cv::Point2f> &points)
    {
            std::vector<cv::Point> int_points(points.begin(), points.end());
            for(int j = 0 ; j < 4; j++){
            cv::circle(bgr_img, int_points[j], 5, cv::Scalar(0, 255, 255), -1);
            cv::line(bgr_img, int_points[j], int_points[(j+1) % 4], cv::Scalar(0 ,255, 0), 2);
            }
    }
    inline void draw_text(
        cv::Mat &img, const std::string &text, const cv::Point &point, double font_scale = 1.0,
        const cv::Scalar &color = cv::Scalar(0, 255, 255), int thickness = 2)
    {
        cv::putText(img, text, point, cv::FONT_HERSHEY_SIMPLEX, font_scale, color, thickness);
    }
    inline void draw_gui(cv::Mat &img, const std::vector<cv::Point2f> &armor_points,
                         const std::string &text, const cv::Point &point   )
    {
        draw_armor(img, armor_points);
        draw_text(img, text, point);
        cv::resize(img, img, cv::Size(0, 0), 0.5, 0.5);
        cv::imshow("Result", img);
    }

    // 预测框：虚线四边形 + 中心十字 + 标签
    inline void draw_predicted_armor(cv::Mat & bgr_img, const std::vector<cv::Point2f> &points,
                                     const cv::Scalar &color = cv::Scalar(255, 255, 0),
                                     const std::string &label = "pred")
    {
        if (points.size() < 4)
            return;

        // 虚线四边形
        for (int j = 0; j < 4; ++j) {
            cv::Point2f a = points[j], b = points[(j + 1) % 4];
            const double len = cv::norm(b - a);
            if (len < 1e-3)
                continue;
            for (double s0 = 0; s0 < len; s0 += 12.0) {
                const double s1 = std::min(len, s0 + 7.0);
                cv::Point p1 = a + (b - a) * float(s0 / len);
                cv::Point p2 = a + (b - a) * float(s1 / len);
                cv::line(bgr_img, p1, p2, color, 2, cv::LINE_AA);
            }
        }

        // 中心十字
        cv::Point2f c(0.f, 0.f);
        for (const auto &p : points) c += p;
        c *= 0.25f;
        cv::drawMarker(bgr_img, cv::Point(c), color, cv::MARKER_CROSS, 16, 2, cv::LINE_AA);

        // 标签：贴在框的左上角外侧，加深色底，避免和观测框的线叠在一起
        if (!label.empty()) {
            float min_x = points[0].x, min_y = points[0].y;
            for (const auto &p : points) { min_x = std::min(min_x, p.x); min_y = std::min(min_y, p.y); }
            const cv::Point org(int(min_x), int(min_y) - 28);
            int baseline = 0;
            const cv::Size ts = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
            cv::rectangle(bgr_img, org + cv::Point(-4, -ts.height - 4),
                          org + cv::Point(ts.width + 4, baseline + 2), cv::Scalar(20, 20, 20), -1);
            cv::putText(bgr_img, label, org, cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
        }
    }

}

#endif