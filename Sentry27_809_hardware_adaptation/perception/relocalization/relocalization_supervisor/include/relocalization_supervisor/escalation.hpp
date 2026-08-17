// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#ifndef RELOCALIZATION_SUPERVISOR__ESCALATION_HPP_
#define RELOCALIZATION_SUPERVISOR__ESCALATION_HPP_

namespace relocalization_supervisor {

enum class EscalationAction {
  none,
  publish_seed,
  blocked_no_fresh_result,
};

// Pure escalation state machine: counts consecutive first-tier rejections
// and requests a seed hand-back after max_rejects. A fresh global result is
// required; otherwise the counter parks one below the threshold and the
// attempt is reported as blocked.
class EscalationPolicy {
public:
  EscalationPolicy(int max_rejects, double cooldown_s)
  : max_rejects_(max_rejects), cooldown_s_(cooldown_s) {}

  // now_s: monotonic seconds supplied by the caller.
  EscalationAction on_status(bool accepted, bool fresh_result, double now_s) {
    if (accepted) {
      consecutive_rejects_ = 0;
      return EscalationAction::none;
    }
    ++consecutive_rejects_;
    if (consecutive_rejects_ < max_rejects_) {
      return EscalationAction::none;
    }
    if (now_s - last_escalation_s_ < cooldown_s_) {
      consecutive_rejects_ = max_rejects_ - 1;
      return EscalationAction::none;
    }
    if (!fresh_result) {
      consecutive_rejects_ = max_rejects_ - 1;
      return EscalationAction::blocked_no_fresh_result;
    }
    consecutive_rejects_ = 0;
    last_escalation_s_ = now_s;
    return EscalationAction::publish_seed;
  }

private:
  int max_rejects_;
  double cooldown_s_;
  int consecutive_rejects_{0};
  double last_escalation_s_{-1.0e9};
};

// The blocked path never advances EscalationPolicy::last_escalation_s_ because
// it has no fresh result to publish. Keep service triggering independently
// bounded so a 2 Hz rejection stream cannot hammer global localization.
class ServiceTriggerLimiter {
public:
  explicit ServiceTriggerLimiter(double cooldown_s) : cooldown_s_(cooldown_s) {}

  bool should_trigger(double now_s) {
    if (now_s - last_service_trigger_s_ < cooldown_s_) {
      return false;
    }
    last_service_trigger_s_ = now_s;
    return true;
  }

private:
  double cooldown_s_;
  double last_service_trigger_s_{-1.0e9};
};

} // namespace relocalization_supervisor

#endif
