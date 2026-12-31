#include "policy.h"

namespace ski {
namespace {
struct Matrix {
    Vec row[3];
    Vec column(int index) const {
        if (index == 0)
            return {row[0].x, row[1].x, row[2].x};
        if (index == 1)
            return {row[0].y, row[1].y, row[2].y};
        return {row[0].z, row[1].z, row[2].z};
    }
    Vec operator*(Vec v) const { return {dot(row[0], v), dot(row[1], v), dot(row[2], v)}; }
    Matrix operator*(const Matrix &b) const {
        Matrix result;
        for (int i = 0; i < 3; ++i)
            result.row[i] = {dot(row[i], b.column(0)), dot(row[i], b.column(1)),
                             dot(row[i], b.column(2))};
        return result;
    }
};
Matrix rotate(int axis, float angle) {
    const float c = cosf(angle), s = sinf(angle);
    if (axis == 0)
        return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
    if (axis == 1)
        return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
    return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}

// Factor the same thigh orientation through the platform's inclined hip axes.
void hip(const float *q, Robot robot, bool reverse, float *out) {
    constexpr float tilt = pi / 18;
    for (int side = 0; side < 2; ++side) {
        const int j = side * 6;
        const float cant = (side == 0 ? 1 : -1) * (robot == T2 ? pi / 12 : pi / 6);
        const float pitch = reverse ? q[j] : q[j] - tilt;
        const float roll = reverse ? q[j + 1] + cant : q[j + 1];
        const Matrix left = reverse ? rotate(1, tilt) * rotate(0, -cant) : rotate(0, cant);
        const Matrix m = left * rotate(1, pitch) * rotate(0, roll) * rotate(2, q[j + 2]) *
                         rotate(1, reverse ? -tilt : tilt);
        out[j] = atan2f(m.row[0].z, m.row[2].z);
        out[j + 1] = -asinf(clip(m.row[1].z, 1)) - (reverse ? 0 : cant);
        out[j + 2] = atan2f(m.row[1].x, m.row[1].y);
    }
}
void anatomical(const float *raw, Robot robot, float *q) {
    for (int i = 0; i < 29; ++i)
        q[i] = (raw[i] - weights.offset[i]) * weights.sign[i];
    hip(raw, robot, true, q);
    for (int i = 0; i < 29; ++i)
        q[i] -= weights.shift[i];
}
} // namespace

Reading read(const Sensors &hardware, Robot robot) {
    Reading r;
    r.gyro = hardware.gyro;
    r.accel = hardware.accel;
    if (robot == G1) {
        copy<29>(r.q, hardware.q);
        copy<29>(r.dq, hardware.dq);
        return r;
    }
    float next[29];
    for (int i = 0; i < 29; ++i)
        next[i] = hardware.q[i] + .001f * hardware.dq[i];
    anatomical(hardware.q, robot, r.q);
    anatomical(next, robot, r.dq);
    for (int i = 0; i < 29; ++i)
        r.dq[i] = (r.dq[i] - r.q[i]) * 1000;
    if (robot == T2) {
        const Matrix base = rotate(2, r.q[12]), waist = base * rotate(0, r.q[13]);
        const Matrix frame = waist * rotate(1, r.q[14]);
        const Vec spin =
            base.column(2) * r.dq[12] + base.column(0) * r.dq[13] + waist.column(1) * r.dq[14];
        r.gyro = frame * r.gyro - spin;
        r.accel = frame * r.accel;
    }
    return r;
}

void joints(const float *q, Robot robot, bool wall, float *target) {
    if (robot == G1) {
        copy<29>(target, q);
    } else {
        float shifted[29];
        for (int i = 0; i < 29; ++i) {
            shifted[i] = q[i] + weights.shift[i];
            target[i] = shifted[i] * weights.sign[i] + weights.offset[i];
        }
        hip(shifted, robot, false, target);
        target[29] = target[30] = 0;
    }
    if (wall || robot != G1) {
        const auto &bounds = wall ? weights.wall_limits : weights.bounds;
        for (int i = 0; i < (robot == T2 ? 31 : 29); ++i)
            target[i] = bound(target[i], bounds[i]);
    }
}
} // namespace ski
