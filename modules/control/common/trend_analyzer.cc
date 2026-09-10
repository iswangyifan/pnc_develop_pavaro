#include "common/trend_analyzer.h"
#include <numeric>

namespace deepway {
namespace control {

void TrendAnalyzer::SetMaxFrame(int max_frame) {
    max_frame_ = static_cast<size_t>(max_frame);
}

void TrendAnalyzer::Push(double input) {
    m_buf.push_back(input);
    if (m_buf.size() > max_frame_) {
        m_buf.pop_front();
    }
}

double TrendAnalyzer::GetMean() const {
    if (m_buf.empty()) return 0.0;
    double sum = std::accumulate(m_buf.begin(), m_buf.end(), 0.0);
    return sum / static_cast<double>(m_buf.size());
}

double TrendAnalyzer::GetStdDev() const {
    if (m_buf.size() < 2) return 0.0;
    double mean = GetMean();
    double sq_sum = 0.0;
    for (auto v : m_buf) {
        sq_sum += (v - mean) * (v - mean);
    }
    return std::sqrt(sq_sum / static_cast<double>(m_buf.size()));
}

double TrendAnalyzer::GetTrendSlope() const {
    size_t n = m_buf.size();
    if (n < 2) return 0.0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_xy = 0.0;
    double sum_xx = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double x = static_cast<double>(i);
        double y = m_buf[i];
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_xx += x * x;
    }
    // 最小二乘 y = k*x + b，返回斜率k
    double k = (static_cast<double>(n) * sum_xy - sum_x * sum_y)
             / (static_cast<double>(n) * sum_xx - sum_x * sum_x);
    return k;
}

void TrendAnalyzer::Clear() {
    m_buf.clear();
}

const std::deque<double>& TrendAnalyzer::Buffer() const {
    return m_buf;
}

}  // namespace control
}  // namespace deepway
