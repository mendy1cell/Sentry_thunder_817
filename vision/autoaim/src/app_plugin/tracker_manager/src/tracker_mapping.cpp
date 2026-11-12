// tracker_mapping — see header; the index mapping is frozen and asserted by
// tests/tracker_mapping_test.cpp (golden values).

#include "tracker_manager/tracker_mapping.hpp"

#include <stdexcept>

namespace tracker_manager
{

int armorClassFromId(const std::string & id)
{
    for (int i = 0; i < kArmorClassCount; ++i) {
        if (id == kArmorClassNames[i])
            return i;
    }
    return -1;
}

Aim mapToAim(const Eigen::VectorXd & state, int armor_class)
{
    if (state.size() != 12)
        throw std::runtime_error("mapToAim: state must be the 12D tracker state");

    // Golden mapping (Target.msg order):
    //   armor_state[0..8] = xc, vxc, yc, vyc, za, vza, yaw, v_yaw, r1
    //   another_R  = r2   (state 9)
    //   delta_y    = dz   (state 10)
    //   another_dz = dz2  (state 11)
    Aim aim;
    for (int i = 0; i < 9; ++i)
        aim.armor_state[i] = state(i);
    aim.armor_class = armor_class;
    aim.another_R = state(9);
    aim.delta_y = state(10);
    aim.another_dz = state(11);
    return aim;
}

TrackResult makeTrackResult(const TargetSnapshot & snapshot,
                            const InputFrameWithNNResults & frame,
                            const CameraExtrinsics & extrinsics)
{
    TrackResult result;
    result.timestamp = frame.input_frame.timestamp;
    result.mode = frame.input_frame.ecs_data.mode;
    result.tf_tree = makeTfTree(frame.input_frame.ecs_data, extrinsics);
    result.armors_num = snapshot.armors_num;
    result.target_id = snapshot.id;
    result.tracking = snapshot.tracking;

    if (snapshot.tracking) {
        const int armor_class = armorClassFromId(snapshot.id);
        result.aims.push_back(mapToAim(snapshot.state, armor_class));
    }
    // Not tracking: aims stays empty and armors_num/target_id keep the
    // snapshot (zeroed) values — rm_vision Target.msg default parity.
    return result;
}

}  // namespace tracker_manager
