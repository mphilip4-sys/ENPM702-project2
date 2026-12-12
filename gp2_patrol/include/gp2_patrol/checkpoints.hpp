#pragma once

namespace gp2_patrol {
struct Checkpoint {
    double x{0.0};
    double y{0.0};
    double heading{0.0};
};

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

}