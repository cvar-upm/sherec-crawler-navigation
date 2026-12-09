#include "lambda_guard.hpp"
#include <utility>

namespace crawler_motion_controller {
LambdaGuard::LambdaGuard(std::function<bool(const Context&)> fn): fn_(std::move(fn)) {}
bool LambdaGuard::evaluate(const Context& c) const noexcept { return fn_(c); }
} // namespace crawler_motion_controller
