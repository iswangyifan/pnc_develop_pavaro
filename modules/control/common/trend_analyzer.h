#ifndef CONTROL_COMMON_TREND_ANALYZER_H_
#define CONTROL_COMMON_TREND_ANALYZER_H_

#include <deque>
#include <cmath>

namespace deepway {
namespace control {

class TrendAnalyzer {
public:
    void SetMaxFrame(int max_frame);
    void Push(double input);
    double GetMean() const;
    // 获取标准差，反映抖动剧烈程度
    double GetStdDev() const;
    /**
     * @brief 简单线性回归斜率，判断变化趋势
     * return: 斜率>0 持续增大；斜率<0 持续减小；≈0基本平稳
     */
    double GetTrendSlope() const;
    // 清空缓存
    void Clear();
    const std::deque<double>& Buffer() const;

private:
    size_t max_frame_ = 10; // 缓存最大帧数
    std::deque<double> m_buf;
};

}  // namespace control
}  // namespace deepway

#endif  // CONTROL_COMMON_TREND_ANALYZER_H_
