#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <vector>

// -------------------------------------------------------------------------
// 枚举与配置结构体
// -------------------------------------------------------------------------
enum class FilterType {
    None,       // 直通 (无滤波)
    LowPass,    // 标准低通 (固定截止频率)
    OneEuro     // 1欧元滤波 (自适应截止频率)
};

struct FilterConfig {
    // [LowPass & OneEuro 共用]
    // 最小截止频率 (Hz)。
    // 对于 LPF，这就是固定的截止频率。
    // 对于 1Euro，这是速度为 0 时的兜底频率 (负责抗抖动)。
    // 建议值: 1.0 ~ 5.0 (越小越稳)
    double min_cutoff = 1.0; 

    // [OneEuro 专用]
    // 速度系数 Beta。
    // 截止频率 = min_cutoff + beta * |speed|
    // Beta 越大，稍微动一下截止频率就飙升 (延迟变低，但更容易抖)。
    // 建议值: 0.001 ~ 0.1 (需要根据数据单位调整，如果是弧度制，可能需要大一点)
    double beta = 0.05;      

    // [OneEuro 专用]
    // 衍生截止频率 (Hz)。用于过滤"速度"信号本身。
    // 一般设为 1.0 Hz 即可。
    double d_cutoff = 1.0;   
};

// -------------------------------------------------------------------------
// 抽象基类 (Interface)
// -------------------------------------------------------------------------
class MotionFilterBase {
public:
    virtual ~MotionFilterBase() = default;
    
    // 核心处理函数：输入原始向量和时间戳，返回滤波后的向量
    virtual Eigen::VectorXd update(const Eigen::VectorXd& rawValue, double timestamp) = 0;
    
    // 重置状态 (用于重新开始或断流重连)
    virtual void reset() = 0;
    
    // 更新参数
    virtual void setConfig(const FilterConfig& config) { m_config = config; }

protected:
    FilterConfig m_config;
    bool m_initialized = false;
    double m_lastTime = -1.0;
    Eigen::VectorXd m_prevValue;
};

// -------------------------------------------------------------------------
// 1. 直通滤波器 (No-Op) - 用于对比测试基准
// -------------------------------------------------------------------------
class NoFilter : public MotionFilterBase {
public:
    Eigen::VectorXd update(const Eigen::VectorXd& rawValue, double timestamp) override {
        return rawValue; // 原样返回
    }
    void reset() override {}
};

// -------------------------------------------------------------------------
// 2. 标准低通滤波器 (Standard Exponential Smoothing)
// -------------------------------------------------------------------------
class LowPassFilter : public MotionFilterBase {
public:
    Eigen::VectorXd update(const Eigen::VectorXd& rawValue, double timestamp) override {
        if (!m_initialized) {
            m_prevValue = rawValue;
            m_lastTime = timestamp;
            m_initialized = true;
            return rawValue;
        }

        double dt = timestamp - m_lastTime;
        m_lastTime = timestamp;
        if (dt <= 0.0) dt = 1e-5; // 保护

        // 计算 Alpha: alpha = 1 / (1 + tau/dt), where tau = 1 / (2*pi*fc)
        // 简化: alpha = dt / (dt + RC)
        double rc = 1.0 / (2.0 * M_PI * m_config.min_cutoff);
        double alpha = dt / (dt + rc);
        
        // 钳位
        if (alpha > 1.0) alpha = 1.0;
        if (alpha < 0.0) alpha = 0.0;

        // 滤波公式: y = y_prev + alpha * (x - y_prev)
        // Eigen 支持直接向量运算
        Eigen::VectorXd filtered = m_prevValue + alpha * (rawValue - m_prevValue);
        
        m_prevValue = filtered;
        return filtered;
    }

    void reset() override {
        m_initialized = false;
        m_lastTime = -1.0;
    }
};

// -------------------------------------------------------------------------
// 3. One Euro Filter (自适应滤波器)
// -------------------------------------------------------------------------
class OneEuroFilter : public MotionFilterBase {
public:
    Eigen::VectorXd update(const Eigen::VectorXd& rawValue, double timestamp) override {
        if (!m_initialized) {
            m_prevValue = rawValue;
            m_prevDeriv = Eigen::VectorXd::Zero(rawValue.size()); // 速度初值为0
            m_lastTime = timestamp;
            m_initialized = true;
            return rawValue;
        }

        double dt = timestamp - m_lastTime;
        m_lastTime = timestamp;
        if (dt <= 0.0) dt = 1e-5;

        // 1. 计算原始速度 (dx/dt)
        Eigen::VectorXd dx = (rawValue - m_prevValue) / dt;

        // 2. 对速度进行低通滤波 (得到平滑的速度估计)
        double rc_d = 1.0 / (2.0 * M_PI * m_config.d_cutoff);
        double alpha_d = dt / (dt + rc_d);
        if(alpha_d > 1.0) alpha_d = 1.0; 
        if(alpha_d < 0.0) alpha_d = 0.0;

        Eigen::VectorXd dx_hat = m_prevDeriv + alpha_d * (dx - m_prevDeriv);

        // 3. 针对每个关节，动态计算截止频率 fc
        // fc = min_cutoff + beta * |speed|
        // 这里的 cutoff 是一个向量，因为每个关节速度不同
        Eigen::VectorXd cutoffs(rawValue.size());
        for(int i=0; i<rawValue.size(); ++i) {
            cutoffs[i] = m_config.min_cutoff + m_config.beta * std::abs(dx_hat[i]);
        }

        // 4. 计算每个关节的 alpha 并滤波位置
        Eigen::VectorXd filtered(rawValue.size());
        for(int i=0; i<rawValue.size(); ++i) {
            double rc = 1.0 / (2.0 * M_PI * cutoffs[i]);
            double alpha = dt / (dt + rc);
            if(alpha > 1.0) alpha = 1.0; 
            
            filtered[i] = m_prevValue[i] + alpha * (rawValue[i] - m_prevValue[i]);
        }

        // 更新状态
        m_prevValue = filtered;
        m_prevDeriv = dx_hat;

        return filtered;
    }

    void reset() override {
        m_initialized = false;
        m_lastTime = -1.0;
        // m_prevDeriv 不需要显式清空，init时会重置
    }

private:
    Eigen::VectorXd m_prevDeriv; // 上一次的平滑速度
};

// -------------------------------------------------------------------------
// 简单工厂函数
// -------------------------------------------------------------------------
inline std::unique_ptr<MotionFilterBase> CreateFilter(FilterType type, FilterConfig config) {
    std::unique_ptr<MotionFilterBase> filter;
    switch (type) {
        case FilterType::None:    filter = std::make_unique<NoFilter>(); break;
        case FilterType::LowPass: filter = std::make_unique<LowPassFilter>(); break;
        case FilterType::OneEuro: filter = std::make_unique<OneEuroFilter>(); break;
    }
    filter->setConfig(config);
    return filter;
}