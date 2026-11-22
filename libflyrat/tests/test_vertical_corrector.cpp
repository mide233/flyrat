// SPDX-License-Identifier: MIT
#include <cmath>
#include <cstdlib>
#include <iostream>

#include "flyrat/estimation/vertical_corrector.hpp"

namespace {

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

bool near(double a, double b, double tol = 1e-6)
{
    return std::fabs(a - b) <= tol;
}

flyrat::estimation::VerticalInput input(double stamp, double z, double vz, bool tof_valid,
    double tof_height, double tof_stamp)
{
    flyrat::estimation::VerticalInput value;
    value.stamp_s = stamp;
    value.z = z;
    value.vz = vz;
    value.vio_valid = true;
    value.tof.valid = tof_valid;
    value.tof.height_m = tof_height;
    value.tof.stamp_s = tof_stamp;
    return value;
}

} // namespace

int main()
{
    flyrat::estimation::VerticalCorrectorConfig config;
    config.init_samples = 1;
    config.kz = 0.5;
    config.kv = 1.0;
    flyrat::estimation::VerticalCorrector corrector(config);

    auto out = corrector.update(input(0.0, 0.0, 0.0, true, 0.1, 0.0));
    check(out.initialized, "initialised after one sample");
    check(near(out.h0, 0.1), "h0 from first sample");
    check(!out.vertical_valid, "not valid during initialisation");

    out = corrector.update(input(0.1, 0.0, 0.0, true, 0.12, 0.1));
    check(out.vertical_valid, "valid after update");
    check(near(out.z, 0.01, 1e-4), "z correction");
    check(near(out.vz, 0.02, 1e-4), "vz correction");

    out = corrector.update(input(0.2, 0.0, 0.0, false, 0.0, 0.0));
    check(out.vertical_valid, "holds through the short timeout");
    check(out.degraded, "degraded during hold");
    check(near(out.z, 0.01), "holds z correction");

    out = corrector.update(input(2.2, 0.0, 0.0, false, 0.0, 0.0));
    check(!out.vertical_valid, "invalid after the long timeout");
    check(near(out.z, 0.0), "returns to raw VIO");

    out = corrector.update(input(2.3, 0.0, 0.0, true, 0.1, 2.3));
    check(out.vertical_valid, "recovers after ToF returns");
    check(near(out.z, 0.0, 1e-6), "recovery is continuous");

    // The first ToF samples can be biased while VIO/ToF settle. A stationary
    // vehicle must slowly re-anchor h0 instead of keeping a constant z offset.
    corrector.reset();
    corrector.update(input(0.0, 0.0, 0.0, true, 0.1, 0.0));
    for (int i = 1; i <= 300; ++i) {
        out = corrector.update(
            input(0.1 * i, 0.0, 0.0, true, 0.12, 0.1 * i));
    }
    check(near(out.error_m, 0.0, 0.005), "stationary h0 re-anchor");
    check(near(out.z, 0.0, 0.005), "stationary z bias removed");

    std::cout << "vertical corrector tests passed\n";
    
    // Shipped defaults: the velocity correction gain is small (a standing
    // height offset times a large gain fabricates a climb rate) and the bias
    // state stays off because this corrector has no propagation model.
    {
        const flyrat::estimation::VerticalCorrectorConfig defaults;
        check(near(defaults.kv, 0.2, 1e-9), "default kv is small");
        check(near(defaults.bias_gain, 0.0, 1e-9), "bias state is off by default");

        flyrat::estimation::VerticalCorrectorConfig cfg = defaults;
        cfg.init_samples = 1;
        flyrat::estimation::VerticalCorrector c(cfg);
        auto o = c.update(input(0.0, 1.0, 0.0, true, 1.02, 0.0));
        o = c.update(input(0.05, 1.0, -0.04, true, 1.02, 0.05));
        check(std::fabs(o.vz) < 0.1,
            "a 2 cm height offset cannot fabricate a large climb rate");
    }

return 0;
}
