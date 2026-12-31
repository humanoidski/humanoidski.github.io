#include "policy.h"

namespace ski {
namespace {
Vec boot(const float *q) {
    const float upper = q[0] - weights.mount, lower = q[3] + q[4] + weights.mount;
    const float a = cosf(lower) * cosf(q[2]), b = cosf(lower) * sinf(q[2]), c = -sinf(lower);
    const float y = cosf(q[1]) * b - sinf(q[1]) * c, z = sinf(q[1]) * b + cosf(q[1]) * c;
    return {cosf(upper) * a + sinf(upper) * z, y, cosf(upper) * z - sinf(upper) * a};
}

Vec estimate(Runout &t, const Reading &r, const float *weights) {
    const auto &q = r.q;
    const auto [x, y, z] = r.gyro;
    const Vec l = boot(q), right = boot(q + 6), forward = (l + right) * .5f;
    const float acceleration = dot(forward, r.accel), vertical = r.accel.z - 9.81f;
    const float signals[] = {acceleration,
                             r.accel.x,
                             (abs(l.y) + abs(right.y)) * .5f,
                             x,
                             y,
                             z,
                             abs(x),
                             abs(y),
                             abs(z),
                             abs(r.accel.y),
                             vertical,
                             abs(vertical),
                             length(r.accel) - 9.81f,
                             1 - forward.x,
                             forward.z,
                             abs(q[3] - q[9]),
                             (abs(q[1]) + abs(q[7])) * .5f,
                             x * x + y * y,
                             z * z,
                             acceleration * t.gliding(),
                             r.accel.x * t.gliding()};
    for (int i = 0; i < 21; ++i)
        t.impulse[i] += .02f * signals[i];
    t.speed = dot<21>(t.impulse, weights) + weights[21];
    return forward;
}

int next_edge(const Controller &s) {
    // The decision uses the previous GRU state and accumulated boot motion.
    float x[36], scores[6];
    pool_history(s.memory, x);
    copy<19>(x + 16, s.finish.impulse);
    x[35] = 1;
    project(x, weights.runout_choice[s.on_wall], scores);
    int best = 0;
    for (int i = 1; i < 6; ++i)
        if (scores[i] > scores[best])
            best = i;
    return best == 0 ? Runout::Release : best + Runout::Edge;
}

void features(const Controller &s, const Reading &r, float *x) {
    const auto &t = s.finish;
    const auto &q = r.q;
    if (t.token == Runout::Recovery) {
        float landing[] = {(q[3] + q[9]) * .5f - weights.base[3],
                           (r.accel.z - 9.81f) * .08f,
                           r.gyro.y * .42f,
                           r.gyro.x * .48f,
                           r.gyro.z * .5f,
                           r.accel.y * .10f,
                           q[3] - q[9],
                           (r.dq[3] - r.dq[9]) * .18f};
        limit(landing, 2);
        copy<8>(x, landing);
        return;
    }
    if (t.gliding()) {
        copy<4>(x, t.motion);
        return;
    }
    const auto &[w, v] = t.rotation;
    const float bank = 2 * (w * v.x + v.y * v.z);
    const float work = 1 - t.relax;
    float lateral[] = {
        t.effort,        t.tail,          q[3] - q[9],      .16f * (r.dq[3] - r.dq[9]),
        .52f * r.gyro.x, .85f * r.gyro.z, r.accel.y * .13f, 1.7f * bank};
    float support[] = {work, abs(t.effort), (q[3] + q[9] - 1.6f) * work, r.gyro.y * .34f * work,
                       (r.accel.z * .14f - 1.45f) * work};
    limit(lateral, 2);
    limit(support, 2);
    const auto &layer = weights.runout_layers[s.on_wall][t.token];
    add_gain<8, 6>(lateral, layer, x);
    add_gain<5, 5>(support, layer + 48, x + 6);
    for (int i = 0; i < 11; ++i)
        x[i] = tanhf(x[i]);
    x[11] = work;
}
} // namespace

void observe_runout(Controller &s, const Reading &r) {
    auto &t = s.finish;
    const bool landing = s.recovery >= 0 && s.jump >= 0;
    if (s.stop >= 0 || (!landing && s.carve < 0)) {
        t.token = Runout::Inactive;
        return;
    }
    const auto &gates = weights.runout_switch[s.on_wall];
    if (!t.active())
        t.token = Runout::Recovery;
    if (t.token == Runout::Recovery) {
        t.load = mix(t.load, min(length(r.accel), 30), .1f);
        if (!s.on_wall) {
            const auto &gate = gates[Runout::Recovery];
            if (t.load * gate[0] + gate[1] <= 0)
                return;
            const auto [x, y, z] = s.orientation.inverse().apply(unit(s.start));
            t.rotation = Quat{1 + z, {y, -x, 0}}.normalized();
        }
        t.token = Runout::Edge;
        s.carve = s.tick;
        s.mode = carve;
    }
    const auto &balance = weights.runout_balance[s.on_wall];
    const bool stable = length(r.gyro) <= balance[0] && abs(r.q[3] - r.q[9]) <= balance[1] &&
                        abs(r.accel.y) <= balance[2] && abs(r.accel.z - 9.81f) <= balance[3] &&
                        1 - t.relax <= balance[4];
    t.steady = mix(t.steady, stable ? 1 : 0, .056f);
    const auto &release = gates[Runout::Release];
    if (t.token == Runout::Release && t.steady * release[0] + release[1] > 0)
        t.token = Runout::Glide;
    const Vec axes = estimate(t, r, s.on_wall ? weights.wall_velocity : weights.run_velocity);
    const auto &gate = gates[t.token];
    const float threshold = s.on_wall ? weights.wall_threshold : weights.run_threshold;
    if (t.gliding() && stable && t.steady * gate[0] + gate[1] > 0 && t.speed <= threshold &&
        s.tick % 2 == 0) {
        t.token = Runout::Inactive;
        s.stop = s.tick;
        s.mode = brake + s.right;
        return;
    }
    const float side = s.on_wall && !s.wall.right ? -1 : 1;
    t.rotation = (t.rotation * Quat{1, r.gyro * .01f}).normalized();
    const Vec forward = t.rotation.apply(axes);
    t.direction = mix(t.direction, side * atan2f(forward.y, forward.x), .16f);
    if (t.token >= Runout::Edge && t.direction * gate[0] + gate[1] > 0)
        t.token = next_edge(s);
    t.effort = mix(t.effort, side * gates[t.token][2], .085f);
    t.tail = mix(t.tail, t.effort, .045f);
    t.relax = mix(t.relax, t.token == Runout::Release || t.gliding() ? 1 : 0, .035f);
    if (t.gliding()) {
        const float motion[] = {r.gyro.x, r.gyro.z, r.accel.y / 12, r.q[3] - r.q[9]};
        for (int i = 0; i < 4; ++i)
            t.motion[i] = mix(t.motion[i], motion[i], .4f);
        s.mode = wait;
    }
}

void decode_runout(const Controller &s, const Reading &r, float *offset) {
    // Decode the new recurrent state using the same sensor projections as training.
    float x[28]{};
    features(s, r, x);
    pool_history(s.memory, x + 12);
    const auto &t = s.finish;
    const int index = t.token == Runout::Recovery ? s.jump : 8 + int(t.gliding());
    const auto &joint = weights.runout_joints[s.on_wall][index];
    for (int i = 0; i < 29; ++i) {
        float change = 0;
        for (int j = 0; j < 28; ++j)
            change += x[j] * joint[j][i];
        const float value = change + joint[28][i] * (s.last[i] - weights.base[i]) + joint[29][i];
        offset[i] = t.gliding() ? clip(value, weights.runout_glide_limit[s.on_wall]) : value;
    }
}
} // namespace ski
