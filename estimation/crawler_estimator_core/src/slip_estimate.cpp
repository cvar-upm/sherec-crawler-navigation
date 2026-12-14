#include "crawler_estimator_core/slip_estimate.hpp"

namespace crawler_estimator
{

const char* toString(SlipSource source)
{
    switch (source) {
    case SlipSource::kNone: return "none";
    case SlipSource::kGyroYaw: return "gyro_yaw";
    case SlipSource::kAccelerometer: return "accelerometer";
    case SlipSource::kOracleLabels: return "oracle_labels";
    case SlipSource::kOracleVelocity: return "oracle_velocity";
    case SlipSource::kFilter: return "filter";
    }
    return "unknown";
}

} // namespace crawler_estimator
