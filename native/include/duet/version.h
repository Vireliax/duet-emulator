#pragma once

#include <string_view>

#ifndef DUET_VERSION
#define DUET_VERSION "0.0.0-dev"
#endif

namespace duet {

std::string_view version() noexcept;

}  // namespace duet
