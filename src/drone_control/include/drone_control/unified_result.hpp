#ifndef DRONE_CONTROL__UNIFIED_RESULT_HPP_
#define DRONE_CONTROL__UNIFIED_RESULT_HPP_

#include <cstdint>
#include <string>

namespace drone::control
{

/// Unified result codes per 开发指南 section 17.2
enum class ResultCode : uint8_t
{
  SUCCESS                   = 0,
  REJECTED_INVALID_STATE    = 1,
  REJECTED_SAFETY_CHECK     = 2,
  INVALID_ARGUMENT          = 3,
  FCU_DISCONNECTED          = 4,
  FCU_COMMAND_DENIED        = 5,
  TIMEOUT                   = 6,
  PREEMPTED                 = 7,
  CANCELLED                 = 8,
  INTERNAL_ERROR            = 9,
};

inline const char * result_code_to_string(ResultCode code)
{
  switch (code) {
    case ResultCode::SUCCESS:                   return "Success";
    case ResultCode::REJECTED_INVALID_STATE:    return "Rejected: invalid state";
    case ResultCode::REJECTED_SAFETY_CHECK:     return "Rejected: safety check failed";
    case ResultCode::INVALID_ARGUMENT:          return "Invalid argument";
    case ResultCode::FCU_DISCONNECTED:          return "FCU disconnected";
    case ResultCode::FCU_COMMAND_DENIED:        return "FCU command denied";
    case ResultCode::TIMEOUT:                   return "Timeout";
    case ResultCode::PREEMPTED:                 return "Preempted";
    case ResultCode::CANCELLED:                 return "Cancelled";
    case ResultCode::INTERNAL_ERROR:            return "Internal error";
    default: return "Unknown";
  }
}

}  // namespace drone::control

#endif  // DRONE_CONTROL__UNIFIED_RESULT_HPP_
