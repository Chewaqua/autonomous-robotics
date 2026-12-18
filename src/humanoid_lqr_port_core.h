#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace humanoid_lqr_port {

inline double smoothStep(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u*u*u*(10.0 + u*(-15.0 + 6.0*u));
}
inline double armOffset(double t, double amplitude) {
    if (t < 1.0) return 0.0;
    if (t < 2.0) return amplitude * smoothStep(t - 1.0);
    if (t < 3.0) return amplitude;
    if (t < 4.0) return amplitude * (1.0 - smoothStep(t - 3.0));
    return 0.0;
}
inline std::vector<double> control(const std::vector<double>& uref,
                                   const std::vector<double>& K,
                                   const std::vector<double>& tangentError,
                                   const std::vector<double>& low,
                                   const std::vector<double>& high) {
    const auto nu = uref.size();
    const auto n = tangentError.size();
    if (!nu || !n || K.size() != nu*n || low.size()!=nu || high.size()!=nu)
        throw std::invalid_argument("LQR matrix/state dimensions do not match");
    std::vector<double> u(nu);
    for (std::size_t i=0; i<nu; ++i) {
        double v = uref[i];
        for (std::size_t j=0; j<n; ++j) v -= K[i*n+j]*tangentError[j];
        u[i] = v;
    }
    return u;
}
inline double shoulderAssist(double target, double actual, double velocity,
                             double kp, double kd, double lever, double limit) {
    if (!(std::isfinite(lever) && std::abs(lever)>1e-9) || !(limit>0))
        throw std::invalid_argument("Invalid shoulder moment arm / assist limit");
    return std::clamp((kp*(target-actual)-kd*velocity)/lever, -limit, limit);
}
}
