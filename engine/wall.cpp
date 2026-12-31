#include "policy.h"

namespace ski {
namespace {
void features(const Controller &s, const Reading &r, float *x) {
    constexpr int selected[] = {0, 1, 2, 3, 6, 7, 8, 9, 12, 13, 14, 15, 16, 22, 23};
    const bool right = s.wall.right;
    for (int i = 0; i < 15; ++i) {
        const int k = selected[i], j = right ? flip(k) : k;
        x[i] = (r.q[j] - weights.base[j]) * (right ? weights.flip_sign[k] : 1) * 1.8f;
    }
    (r.gyro * .28f).write(x + 15);
    (r.accel * .047f).write(x + 18);
    if (right)
        for (int i = 0; i < 6; ++i)
            x[15 + i] *= weights.flip_sign[58 + i];
    for (int i = 0; i < 12; ++i) {
        const int start = (i / 4) * 32 + (right ? 3 - i % 4 : i % 4) * 2;
        float sum = 0;
        for (int j = 0; j < 4; ++j)
            sum += s.current[start + 8 * j] + s.current[start + 8 * j + 1];
        x[21 + i] = sum / 8 * .086f;
    }
    pool_history(s.memory, x + 33);
    for (int i = 0; i < 49; ++i)
        x[i] = clip(x[i], 3);
}

void decide(Controller &s, const float *x, const float *encoded, int wall) {
    const auto &w = weights;
    auto &state = s.wall;
    if (state.tricks[wall] >= 0)
        return;
    float ready = w.wall_approach[224][wall];
    for (int i = 0; i < 224; ++i)
        ready += encoded[i] * w.wall_approach[i][wall];
    if (ready < 0)
        return;
    float score[2];
    for (int j = 0; j < 2; ++j) {
        float value = w.wall_choice[wall][49][j];
        for (int i = 0; i < 49; ++i) {
            const float centered = (x[i] - w.wall_mean[wall][i]) / w.wall_scale[wall][i];
            value += clip(centered, 4) * w.wall_choice[wall][i][j];
        }
        state.values[wall][j] = clamp(value, 0, 1);
        score[j] = state.values[wall][j] + .1f * draws[8 + 2 * wall + j];
    }
    state.tricks[wall] = state.request[wall] >= 0 ? state.request[wall] : int(score[1] > score[0]);
    state.committed[wall] = s.tick;
}

Quat align_wall(Quat rotation, const float *sensed) {
    const auto &w = weights;
    float x[53], delta[3];
    rotation.v.write(x);
    copy<49>(x + 3, sensed);
    for (int i = 0; i < 52; ++i)
        x[i] = clip((x[i] - w.wall_offset_mean[i]) / w.wall_offset_scale[i], 3);
    x[52] = 1;
    project(x, w.wall_offset, delta);
    const Vec v = vec(delta);
    return (rotation * Quat{root(max(0, 1 - dot(v, v))), v}).normalized();
}
} // namespace

void ride(Controller &s, const Reading &r) {
    auto &wall = s.wall;
    const auto &w = weights;
    float *real = wall.features, *imag = real + 192, *x = imag + 192;
    features(s, r, x);
    float encoded[224];
    project(x, w.wall_project, encoded);
    for (float &y : encoded)
        y = tanhf(y);
    if (s.tick % 2 && s.valid && (wall.phase == 0 || wall.phase == 3))
        decide(s, x, encoded, wall.phase / 3);
    if (wall.phase < 6) {
        const int phase = wall.phase;
        float score = w.wall_detect[224][phase];
        for (int i = 0; i < 224; ++i)
            score += encoded[i] * w.wall_detect[i][phase];
        if (score >= 0)
            ++wall.phase;
    }
    float input[192];
    project(x, w.wall_input, input);
    for (int i = 0; i < 192; ++i) {
        const float c = w.wall_rotate[0][i], d = w.wall_rotate[1][i];
        const float original = real[i], force = w.wall_drive[wall.phase][i] + input[i];
        real[i] = c * original - d * imag[i] + force;
        imag[i] = c * imag[i] + d * original;
    }
    if (wall.phase >= 5 && s.recovery < 0)
        s.recovery = s.tick;
    if (wall.phase == 6 && s.carve < 0) {
        const auto [x0, y, z] = unit(s.start);
        const float half = .5f * atan2f(y, -x0), c = cosf(half), d = sinf(half);
        const Quat start = {(1 + z) * c, {c * y + d * x0, d * y - c * x0, (1 + z) * d}};
        s.finish.rotation = align_wall(start.normalized() * s.orientation, x);
        s.carve = s.tick;
        s.mode = carve;
    }
}

void wall_command(Controller &s) {
    const auto &w = weights;
    const auto &wall = s.wall;
    float signal[16], action[29], delta[29]{};
    project(wall.features, w.wall_readout, signal);
    if (wall.right)
        for (int j = 0; j < 16; ++j)
            signal[j] *= w.wall_mirror[j];
    project(signal, w.wall_motor, action);
    const int side = wall.phase < 4 ? 0 : 1;
    if (wall.phase >= 1 && wall.phase < 6 && wall.tricks[side] == 1)
        project(wall.features, w.wall_gestures[side], delta);
    for (int i = 0; i < 29; ++i)
        s.last[i] =
            w.base[i] + action[i] + (wall.right ? delta[flip(i)] * w.flip_sign[i] : delta[i]);
}
} // namespace ski
