#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace batchlio {

struct AdaptiveResidualConfig {
    double initial_threshold = 0.20;
    double minimum_threshold = 0.03;
    double maximum_threshold = 0.50;
    double standard_deviation_multiplier = 3.0;
    double ema_alpha = 0.10;
};

class AdaptiveResidualThreshold {
public:
    explicit AdaptiveResidualThreshold(
        const AdaptiveResidualConfig& config = AdaptiveResidualConfig{})
        : config_(config) {
        Validate(config_);
        Reset();
    }

    void Reset() {
        threshold_ = std::max(config_.minimum_threshold,
                              std::min(config_.maximum_threshold,
                                       config_.initial_threshold));
        updates_ = 0;
    }

    bool Update(double residual_squared_sum, std::size_t residual_count) {
        if (residual_count == 0 || !(residual_squared_sum >= 0.0) ||
            !std::isfinite(residual_squared_sum)) {
            return false;
        }
        const double rms = std::sqrt(residual_squared_sum /
                                     static_cast<double>(residual_count));
        const double observed = std::max(
            config_.minimum_threshold,
            std::min(config_.maximum_threshold,
                     config_.standard_deviation_multiplier * rms));
        threshold_ = (1.0 - config_.ema_alpha) * threshold_ +
                     config_.ema_alpha * observed;
        threshold_ = std::max(config_.minimum_threshold,
                              std::min(config_.maximum_threshold, threshold_));
        ++updates_;
        return true;
    }

    double threshold() const { return threshold_; }
    std::size_t updates() const { return updates_; }
    const AdaptiveResidualConfig& config() const { return config_; }

    static void Validate(const AdaptiveResidualConfig& config) {
        if (!(config.minimum_threshold > 0.0) ||
            !(config.maximum_threshold >= config.minimum_threshold) ||
            !std::isfinite(config.minimum_threshold) ||
            !std::isfinite(config.maximum_threshold) ||
            !std::isfinite(config.initial_threshold) ||
            !(config.standard_deviation_multiplier > 0.0) ||
            !std::isfinite(config.standard_deviation_multiplier) ||
            !(config.ema_alpha > 0.0 && config.ema_alpha <= 1.0) ||
            !std::isfinite(config.ema_alpha)) {
            throw std::invalid_argument("invalid adaptive residual threshold configuration");
        }
    }

private:
    AdaptiveResidualConfig config_;
    double threshold_ = 0.20;
    std::size_t updates_ = 0;
};

inline double CauchyWeight(double residual, double scale) {
    if (!(scale > 0.0) || !std::isfinite(scale)) return 1.0;
    const double ratio = residual / scale;
    return 1.0 / (1.0 + ratio * ratio);
}

}  // namespace batchlio
