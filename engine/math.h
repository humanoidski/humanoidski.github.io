#pragma once

// The freestanding WASM module imports only scalar math functions.
extern "C" {
float sinf(float);
float cosf(float);
float asinf(float);
float atan2f(float, float);
float tanhf(float);
float expf(float);
}

#define API extern "C" __attribute__((visibility("default")))

namespace ski {
constexpr float pi = 3.14159265358979323846f;
inline float min(float a, float b) {
    return a < b ? a : b;
}
inline float max(float a, float b) {
    return a > b ? a : b;
}
inline float abs(float a) {
    return __builtin_fabsf(a);
}
inline float root(float a) {
    return __builtin_sqrtf(a);
}
inline float clamp(float a, float lo, float hi) {
    return min(hi, max(lo, a));
}
inline float clip(float a, float limit) {
    return clamp(a, -limit, limit);
}
inline float mix(float x, float y, float t) {
    return x + (y - x) * t;
}
inline float sigmoid(float x) {
    return 1 / (1 + expf(-x));
}

struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec operator*(float a) const { return {x * a, y * a, z * a}; }
    Vec operator/(float a) const { return {x / a, y / a, z / a}; }
    Vec mirror(float side) const { return {x, y * side, z}; }
    void write(float *p) const {
        p[0] = x;
        p[1] = y;
        p[2] = z;
    }
};
inline Vec vec(const float *p) {
    return {p[0], p[1], p[2]};
}
inline float dot(Vec a, Vec b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Vec cross(Vec a, Vec b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec v) {
    return root(dot(v, v));
}
inline Vec unit(Vec v) {
    const float n = length(v);
    return n > 0 ? v * (1 / n) : Vec{};
}

struct Quat {
    float w;
    Vec v;
    Quat inverse() const { return {w, v * (-1)}; }
    Quat normalized() const {
        const float n = root(w * w + dot(v, v));
        return {w / n, v / n};
    }
    Quat operator*(Quat q) const {
        return {w * q.w - dot(v, q.v), q.v * w + v * q.w + cross(v, q.v)};
    }
    // Same evaluation order as Warp's unit-quaternion rotation.
    Vec rotate(Vec x) const {
        return x * (2 * w * w - 1) + v * (2 * dot(v, x)) + cross(v, x) * w * 2;
    }
    Vec apply(Vec x) const {
        const Vec delta = cross(v, x) * 2;
        return x + delta * w + cross(v, delta);
    }
};

template <int N> inline void copy(float *to, const float *from) {
    __builtin_memcpy(to, from, N * sizeof(float));
}
template <int N> inline void limit(float (&a)[N], float bound) {
    for (float &x : a)
        x = clip(x, bound);
}
} // namespace ski
