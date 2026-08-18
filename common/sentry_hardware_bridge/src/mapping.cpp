// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

#include "sentry_hardware_bridge/mapping.hpp"

namespace sentry_hardware_bridge {

MappingState observe_robot_status(const MappingState &,
                                  const RobotStatus &status) noexcept {
  return MappingState{status.team_color};
}

GameStatusPatch map_game_status(const GameStatus &status) noexcept {
  return GameStatusPatch{status.stage_remain_time_seconds};
}

RobotStatusPatch map_robot_status(const RobotStatus &status) noexcept {
  return RobotStatusPatch{status.robot_id, status.current_hp};
}

TeamHpResult map_team_hp(const MappingState &state,
                         const AllRobotHp &hp) noexcept {
  if (!state.team_color.has_value()) {
    return MappingError{MappingErrorCode::missing_team_color,
                        "robot_status.team_color",
                        "team-dependent HP patch is unavailable"};
  }
  switch (*state.team_color) {
  case TeamColor::red:
    return TeamHpPatch{hp.red_1_robot_hp, hp.red_2_robot_hp,  hp.red_3_robot_hp,
                       hp.red_4_robot_hp, hp.red_7_robot_hp,  hp.red_outpost_hp,
                       hp.red_base_hp,    hp.blue_outpost_hp, hp.blue_base_hp};
  case TeamColor::blue:
    return TeamHpPatch{
        hp.blue_1_robot_hp, hp.blue_2_robot_hp, hp.blue_3_robot_hp,
        hp.blue_4_robot_hp, hp.blue_7_robot_hp, hp.blue_outpost_hp,
        hp.blue_base_hp,    hp.red_outpost_hp,  hp.red_base_hp};
  }
  return MappingError{MappingErrorCode::missing_team_color,
                      "robot_status.team_color",
                      "team-dependent HP patch is unavailable"};
}

} // namespace sentry_hardware_bridge
