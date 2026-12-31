#include "policy.h"

namespace ski {
Weights weights;
float draws[12];
namespace {
Sensors sensors;
constinit Controller policy{};
float command[31], status[32];
} // namespace

API Weights *weights_buffer() {
    return &weights;
}
API int weights_size() {
    return sizeof(weights);
}
API Sensors *sensor_buffer() {
    return &sensors;
}
API float *draw_buffer() {
    return draws;
}
API float *command_buffer() {
    return command;
}
API float *status_buffer() {
    return status;
}
API void reset_policy(int robot, float x, float y, float z, int right, int request, int first,
                      int second, int coast) {
    auto &s = policy;
    s = Controller{};
    s.robot = Robot(robot);
    s.start = {x, y, z};
    if (s.robot == T2) {
        s.start.x = cosf(.24f) * x + sinf(.24f) * z;
        s.start.z = cosf(.24f) * z - sinf(.24f) * x;
    }
    s.right = right;
    s.request = request;
    s.coast = coast;
    s.on_wall = !s.coast && abs(y) > .6f;
    s.wall.right = y < 0;
    s.wall.request[0] = first;
    s.wall.request[1] = second;
    copy<29>(s.last, weights.base);
}
API void request_stop() {
    policy.coast = true;
    policy.mode = brake + policy.right;
    if (policy.jump < 0)
        policy.committed = policy.tick;
    policy.stop = policy.tick;
}

// The controller has no access to world position, terrain parameters or course labels.
API void control() {
    auto &s = policy;
    const Reading r = read(sensors, s.robot);
    perceive(s, r);
    if (s.tick % 2 == 0 && s.jump >= 0 && s.mode == air + s.jump) {
        const float *detector = weights.run_landing[s.jump];
        if (dot<256>(s.memory, detector) + detector[256] > 0) {
            s.recovery = s.tick;
            s.mode = wait;
        }
    }
    if (s.on_wall && !s.coast && s.carve < 0)
        ride(s, r);
    observe_runout(s, r);
    motor(s, r);
    const bool active = s.on_wall && s.carve < 0 && !s.coast;
    if (active)
        wall_command(s);
    joints(s.last, s.robot, active, command);
    const int state[] = {s.tick,
                         s.mode,
                         s.committed,
                         s.jump,
                         s.recovery,
                         s.carve,
                         s.stop,
                         s.wall.phase,
                         s.wall.tricks[0],
                         s.wall.tricks[1],
                         s.wall.committed[0],
                         s.wall.committed[1],
                         int(s.on_wall),
                         s.finish.token,
                         int(s.valid),
                         int(s.finish.gliding())};
    for (int i = 0; i < 16; ++i)
        status[i] = float(state[i]);
    copy<8>(status + 16, s.utility);
    copy<2>(status + 24, s.wall.values[0]);
    copy<2>(status + 26, s.wall.values[1]);
    status[28] = s.coverage;
    status[29] = s.bend;
    status[30] = s.finish.speed;
    status[31] = s.finish.steady;
    ++s.tick;
}
} // namespace ski
