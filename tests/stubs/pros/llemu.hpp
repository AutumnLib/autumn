#pragma once

#include <cstdint>
#include <string>

namespace pros::lcd {

inline void clear() {}
inline void set_text(std::int32_t, const std::string&) {}
inline void set_text(std::int32_t, const char*) {}

} // namespace pros::lcd