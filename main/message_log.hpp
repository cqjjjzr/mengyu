#pragma once

#include <functional>
#include <string_view>

namespace mengyu::pm
{
using update_message_func_t = std::function<void(std::string_view)>;
}