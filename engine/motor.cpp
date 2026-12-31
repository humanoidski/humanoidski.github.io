#include "policy.h"

namespace ski {
namespace {
void history(const float *input, float *memory) {
    const auto &w = weights;
    float gates[768], hidden[768];
    dense(w.history_weight_ih_l0, w.history_bias_ih_l0, input, gates);
    dense(w.history_weight_hh_l0, w.history_bias_hh_l0, memory, hidden);
    for (int i = 0; i < 256; ++i) {
        const float reset = sigmoid(gates[i] + hidden[i]);
        const float update = sigmoid(gates[i + 256] + hidden[i + 256]);
        const float candidate = tanhf(gates[i + 512] + reset * hidden[i + 512]);
        memory[i] = mix(candidate, memory[i], update);
    }
}

void head(const float *input, const float *memory, float *estimate) {
    const auto &w = weights;
    float combined[384], x[256], y[192];
    copy<256>(combined, memory);
    copy<128>(combined + 256, input);
    dense<silu>(w.head_0_weight, w.head_0_bias, combined, x);
    dense<silu>(w.head_2_weight, w.head_2_bias, x, y);
    dense(w.head_4_weight, w.head_4_bias, y, estimate);
}

void feedback(const float *packet, const float *row, const float *memory, float *offset) {
    const float *q = packet, *dq = q + 29, *gyro = dq + 29, *accel = gyro + 3,
                *orientation = accel + 3, *last = packet + 196;
    const float w = orientation[0], i = orientation[1], j = orientation[2], k = orientation[3];
    const float split = q[3] - q[9], rate = .23f * (dq[3] - dq[9]);
    const float amplitude = root(split * split + rate * rate + .08f);
    float sensed[] = {
        split,         .14f * (dq[3] - dq[9]), gyro[0] * .4f,       gyro[1] * .4f,
        gyro[2] * .4f, accel[1] * .08f,        4 * (i * k - w * j), 4 * (j * k + w * i)};
    float track[8];
    for (int n = 0; n < 8; ++n) {
        const int ch = n < 4 ? n : n + 2;
        track[n] = ((last[ch] - q[ch]) - .04f * dq[ch]) * 8;
    }
    float stance[] = {4 * (w * k + i * j),       split / amplitude,       rate / amplitude,
                      2 * (amplitude - .7f),     2 * (q[3] + q[9] - 2),   2 * (q[1] + .05f * dq[1]),
                      2 * (q[7] + .05f * dq[7]), (accel[2] - 9.81f) * .2f};
    float arm[] = {split,     .14f * (dq[3] - dq[9]), .4f * gyro[0],       .4f * gyro[2],
                   2 * q[12], q[3] + q[9] - 2,        4 * (j * k + w * i), 1};
    limit(sensed, 3);
    limit(track, 2.5f);
    limit(stance, 2.5f);
    limit(arm, 3);
    float correction[29]{};
    add_gain<8, 15>(sensed, row + 90, correction);
    add_gain<8, 14>(arm, row + 210, correction + 15);
    add_gain<8, 15>(track, row + 322, correction);
    add_gain<8, 15>(stance, row + 442, correction);
    if (weights.has_adaptive) {
        float factors[9];
        for (int n = 0; n < 3; ++n) {
            const float *decoder = row + 697 + 257 * n;
            const float a = clip(dot<256>(decoder, memory) + decoder[256], 1.5f);
            factors[3 * n] = a;
            factors[3 * n + 1] = a * stance[1];
            factors[3 * n + 2] = a * stance[2];
        }
        add_gain<9, 15>(factors, row + 562, correction);
    }
    for (int n = 0; n < 29; ++n)
        offset[n] += correction[n];
}
} // namespace

void motor(Controller &s, const Reading &r) {
    const auto &w = weights;
    const Vec delta = (s.gyro + r.gyro) * (s.tick > 0 ? .005f : 0);
    s.orientation = (s.orientation * Quat{1, delta}).normalized();
    s.gyro = r.gyro;
    if (s.finish.gliding()) {
        const auto &q = r.q;
        const float pitch = -.25f * (q[0] + q[3] + q[4] + q[6] + q[9] + q[10]);
        s.orientation = {cosf(pitch), {0, sinf(pitch), 0}};
    }
    float raw[225], packet[225], x[225];
    copy<29>(raw, r.q);
    copy<29>(raw + 29, r.dq);
    r.gyro.write(raw + 58);
    r.accel.write(raw + 61);
    raw[64] = s.orientation.w;
    s.orientation.v.write(raw + 65);
    copy<32>(raw + 68, s.code);
    copy<96>(raw + 100, s.current);
    copy<29>(raw + 196, s.last);
    const bool mirror = s.mode == 3 || s.mode == 5 || s.mode == brake + 1;
    for (int i = 0; i < 225; ++i)
        packet[i] = mirror ? raw[flip(i)] * w.flip_sign[i] : raw[i];
    for (int i = 0; i < 29; ++i) {
        x[i] = (packet[i] - w.base[i]) / w.scale[i];
        x[196 + i] = (packet[196 + i] - w.base[i]) / w.scale[i] * w.reliance;
    }
    for (int i = 29; i < 196; ++i) {
        const float scale = i < 58    ? .16f
                            : i < 61  ? .4f
                            : i < 64  ? .04f
                            : i < 68  ? 2
                            : i < 100 ? .32f
                                      : .045f;
        x[i] = packet[i] * scale;
    }
    limit(x, 4);
    const float *row = w.option_weight[s.mode - int(mirror)];
    float adjusted[1468];
    if (s.stop >= 0 && s.carve >= 0) {
        const float *brake_gain = s.on_wall ? w.wall_brake : w.run_brake;
        for (int i = 0; i < 1468; ++i)
            adjusted[i] = row[i] + brake_gain[i];
        row = adjusted;
    }
    float first[128], input[128], offset[29];
    dense<silu>(w.proprio_0_weight, w.proprio_0_bias, x, first);
    dense(w.proprio_2_weight, w.proprio_2_bias, first, input);
    const bool turning = s.finish.active() && s.mode == carve;
    copy<32>(input + 96, turning ? w.runout_carve_code[s.on_wall] : row);
    history(input, s.memory);
    if (s.finish.active()) {
        decode_runout(s, r, offset);
    } else {
        head(input, s.memory, offset);
        for (int i = 0; i < 29; ++i)
            offset[i] = offset[i] * (1 + row[61 + i]) + row[32 + i];
        feedback(packet, row, s.memory, offset);
        for (int i = 0; i < 29; ++i)
            offset[i] *= w.scale[i];
    }
    const bool waiting = s.mode == wait && !s.finish.active();
    for (int i = 0; i < 29; ++i) {
        const int j = mirror ? flip(i) : i;
        const float action = (w.base[j] + offset[j]) * (mirror ? w.flip_sign[i] : 1);
        const bool fixed = i == 4 || i == 5 || i == 10 || i == 11;
        s.last[i] = fixed || waiting ? w.base[i] : bound(action, w.limits[i]);
    }
}
} // namespace ski
