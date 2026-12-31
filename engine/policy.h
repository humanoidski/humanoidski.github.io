#pragma once
#include "layout.h"
#include "math.h"

namespace ski {
constexpr int carve = 2, air = 8, wait = 16, brake = 17;
enum Robot { G1, T2, H2 };
struct Sensors {
    float q[31], dq[31];
    Vec gyro, accel;
};
static_assert(sizeof(Sensors) == 68 * 4);
struct Reading {
    float q[29], dq[29];
    Vec gyro, accel;
};

struct Runout {
    enum { Inactive = -1, Recovery, Glide, Release, Edge };
    int token = Inactive;
    Quat rotation{1, {}};
    float direction = 0, effort = 0, tail = 0, load = 0, relax = 0, steady = 0;
    float motion[4]{}, impulse[21]{}, speed = 0;
    bool active() const { return token != Inactive; }
    bool gliding() const { return token == Glide; }
};
struct Wall {
    int phase = 0;
    int tricks[2] = {-1, -1}, committed[2] = {-1, -1};
    int request[2] = {-1, -1};
    bool right = false;
    float features[433]{};
    float values[2][2]{};
};
struct Controller {
    Robot robot;
    int tick = 0, mode = wait, committed = -1, jump = -1, recovery = -1, carve = -1, stop = -1;
    int right = 0, request = -1;
    bool coast = false, fast = false, valid = false, on_wall = false;
    Vec start{}, gyro{};
    Quat orientation{1, {}};
    float imu[6]{}, memory[256]{}, last[29]{};
    float code[32]{}, current[96]{}, visual[4]{}, utility[8]{};
    float coverage = 0, visibility = 0, bend = 0, prior_bend = 0, prior_phase = 0;
    Wall wall;
    Runout finish;
};

extern Weights weights;
extern float draws[12];
extern float image[576];
Reading read(const Sensors &hardware, Robot robot);
void joints(const float *q, Robot robot, bool wall, float *target);
void motor(Controller &s, const Reading &r);
void perceive(Controller &s, const Reading &r);
void ride(Controller &s, const Reading &r);
void wall_command(Controller &s);
void observe_runout(Controller &s, const Reading &r);
void decode_runout(const Controller &s, const Reading &r, float *offset);

inline void pool_history(const float *memory, float *out) {
    for (int i = 0; i < 16; ++i) {
        float sum = 0;
        for (int j = 0; j < 16; ++j)
            sum += memory[i * 16 + j];
        out[i] = sum / 16;
    }
}

// SIMD dot products for the exported row-major linear layers.
template <int N> inline float dot(const float *a, const float *b) {
    using Lane = float __attribute__((vector_size(16)));
    Lane accum{};
    for (int i = 0; i < N - N % 4; i += 4) {
        Lane x, y;
        __builtin_memcpy(&x, a + i, sizeof(x));
        __builtin_memcpy(&y, b + i, sizeof(y));
        accum += x * y;
    }
    float sum = (accum[0] + accum[2]) + (accum[1] + accum[3]);
    for (int i = N - N % 4; i < N; ++i)
        sum += a[i] * b[i];
    return sum;
}

enum Activation { linear, silu, tanh };
template <Activation fn = linear, int M, int N>
inline void dense(const float (&w)[M][N], const float (&bias)[M], const float *x, float *out) {
    for (int i = 0; i < M; ++i) {
        const float value = bias[i] + dot<N>(w[i], x);
        if constexpr (fn == silu)
            out[i] = value * sigmoid(value);
        if constexpr (fn == tanh)
            out[i] = tanhf(value);
        if constexpr (fn == linear)
            out[i] = value;
    }
}
template <int M, int N> inline void project(const float *x, const float (&w)[M][N], float *out) {
    for (int j = 0; j < N; ++j)
        out[j] = 0;
    for (int i = 0; i < M; ++i)
        for (int j = 0; j < N; ++j)
            out[j] += x[i] * w[i][j];
}
template <int M, int N> inline void add_gain(const float *x, const float *w, float *out) {
    for (int j = 0; j < N; ++j) {
        float sum = 0;
        for (int i = 0; i < M; ++i)
            sum += x[i] * w[i * N + j];
        out[j] += sum;
    }
}
inline int flip(int index) {
    return int(weights.flip_index[index]);
}
inline float bound(float value, const float *bounds) {
    return clamp(value, bounds[0], bounds[1]);
}
} // namespace ski
