#pragma once
#include "layout.h"
#include "math.h"

namespace ski {
struct Wrench {
    Vec force, torque;
};
struct Velocity {
    Vec omega, linear;
};

// MuJoCo spatial velocities are relative to the tree COM.
struct World {
    Vec ipos[40];
    Quat quat[40];
    Vec com[40];
    Velocity velocity[40];
    Vec pos[40];
    Wrench force[40];
    float loads[4];
};
static_assert(sizeof(World) == (40 * (3 + 4 + 3 + 6 + 3 + 6) + 4) * 4);
extern World world;
extern Terrain hill;
extern float image[576];

struct Surface {
    float z, dx, dy;
    Vec normal() const { return unit({-dx, -dy, 1}); }
};

inline Surface surface(float x, float y) {
    const float *p = hill.pieces[0];
    for (int i = 1; i < int(hill.n_pieces) && x >= hill.pieces[i][0]; ++i)
        p = hill.pieces[i];
    const float dx = x - p[0];
    const float z = p[1] + dx * (p[2] + .5f * dx * p[3]), gx = p[2] + dx * p[3];
    const auto &[width, radius, lip, end] = hill.pipe;
    if (radius > 0) {
        const float u = max(x - end, 0), s = abs(y) - width - .05f * u * u;
        if (s >= root(lip * (2 * radius - lip)))
            return {z + lip, gx, 0};
        if (s > 0) {
            const float dz = root(radius * radius - s * s);
            return {z + (radius - dz), gx - .1f * u * s / dz, __builtin_copysignf(s / dz, y)};
        }
    }
    const auto &[h, l, breadth, onset] = hill.bumps;
    if (h > 0 && x > onset) {
        const float a = pi * (x - onset) / l, s = sinf(a);
        const float b = (2 * pi / breadth) * y - pi * .5f * s, row = .58f + .42f * cosf(b);
        const float ds = (pi / l) * cosf(a), sb = sinf(b);
        return {z + h * s * s * row, gx + h * ds * s * (2 * row + .21f * pi * s * sb),
                -h * (.84f * pi / breadth) * s * s * sb};
    }
    return {z, gx, 0};
}
inline float gap(Vec p) {
    return surface(p.x, p.y).z - p.z;
}
} // namespace ski
