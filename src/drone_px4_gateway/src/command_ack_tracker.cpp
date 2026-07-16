#include "drone_px4_gateway/command_ack_tracker.hpp"

namespace drone::px4_gateway
{

CommandAckTracker::CommandAckTracker(rclcpp::Node & node)
  : node_(node)
{
}

void CommandAckTracker::register_pending(uint32_t command_id, int timeout_ms)
{
  auto p = std::make_shared<Pending>();
  p->sent_at = steady_clock_.now();
  p->timeout_ms = timeout_ms;

  std::lock_guard<std::mutex> lock(mutex_);
  pending_[command_id] = p;
}

AckResult CommandAckTracker::wait_for_ack(uint32_t command_id)
{
  std::shared_ptr<Pending> pending;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = pending_.find(command_id);
    if (it == pending_.end()) {
      AckResult r;
      r.code = AckResult::UNKNOWN;
      r.message = "Not registered";
      return r;
    }
    pending = it->second;
  }

  std::unique_lock<std::mutex> cv_lock(pending->cv_mutex);
  bool completed = pending->cv.wait_for(
    cv_lock,
    std::chrono::milliseconds(pending->timeout_ms),
    [&pending] { return pending->completed; });

  if (!completed) {
    AckResult r;
    r.code = AckResult::TIMEOUT;
    r.message = "ACK timeout";
    return r;
  }

  return pending->result;
}

void CommandAckTracker::on_ack(const px4_msgs::msg::VehicleCommandAck & ack)
{
  std::shared_ptr<Pending> pending;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = pending_.find(ack.command);
    if (it == pending_.end()) return;
    pending = it->second;
  }

  AckResult result;
  result.raw_result = ack.result;
  switch (ack.result) {
    case 0: result.code = AckResult::SUCCESS; result.message = "Accepted"; break;
    case 5: result.code = AckResult::SUCCESS; result.message = "In progress"; break;
    case 2: result.code = AckResult::DENIED;  result.message = "Denied"; break;
    case 1: result.code = AckResult::DENIED;  result.message = "Temporarily rejected"; break;
    case 3: result.code = AckResult::DENIED;  result.message = "Unsupported"; break;
    case 4: result.code = AckResult::DENIED;  result.message = "Failed"; break;
    case 6: result.code = AckResult::DENIED;  result.message = "Cancelled"; break;
    default: result.code = AckResult::UNKNOWN; result.message = "Unknown"; break;
  }

  {
    std::lock_guard<std::mutex> cv_lock(pending->cv_mutex);
    pending->result = result;
    pending->completed = true;
  }
  pending->cv.notify_one();

  // Clean up
  std::lock_guard<std::mutex> lock(mutex_);
  pending_.erase(ack.command);
}

void CommandAckTracker::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Notify all pending entries as cancelled
  for (auto & [cmd_id, p] : pending_) {
    std::lock_guard<std::mutex> cv_lock(p->cv_mutex);
    if (!p->completed) {
      p->result.code = AckResult::TIMEOUT;
      p->result.message = "PX4 restart detected";
      p->completed = true;
      p->cv.notify_one();
    }
  }
  pending_.clear();
}

void CommandAckTracker::check_timeouts()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto now = steady_clock_.now();
  for (auto it = pending_.begin(); it != pending_.end(); ) {
    auto & p = it->second;
    double elapsed_ms = (now - p->sent_at).seconds() * 1000.0;
    if (elapsed_ms > p->timeout_ms) {
      std::lock_guard<std::mutex> cv_lock(p->cv_mutex);
      if (!p->completed) {
        p->result.code = AckResult::TIMEOUT;
        p->result.message = "ACK timeout";
        p->completed = true;
        p->cv.notify_one();
      }
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace drone::px4_gateway
