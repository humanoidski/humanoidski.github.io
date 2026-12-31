#include "simulation.h"

namespace ski {
World world;
Terrain hill;

namespace {
struct Interval {
    float a, b;
};
struct Wet {
    Interval part[2];
};
struct Anchor {
    Vec point;
    bool loaded;
};
Anchor anchors[2][2][62];

// The quadratic gap may leave two immersed ends over a hollow.
Wet immersed(float a0, float mid, float a1) {
    const float a = 2 * (a1 + a0 - 2 * mid), b = a1 - a0 - a;
    if (abs(a) < 1e-9f) {
        if (a0 <= 0 && a1 <= 0)
            return {};
        if (a0 > 0 && a1 > 0)
            return {{{0, 1}, {}}};
        const float cut = a0 / (a0 - a1);
        return a0 > 0 ? Wet{{{0, cut}, {}}} : Wet{{{cut, 1}, {}}};
    }
    const float disc = b * b - 4 * a * a0;
    if (disc <= 0)
        return a > 0 ? Wet{{{0, 1}, {}}} : Wet{};
    const float q = -.5f * (b + __builtin_copysignf(root(disc), b));
    const float u = clamp(q / a, 0, 1), v = clamp(a0 / q, 0, 1);
    const float lo = min(u, v), hi = max(u, v);
    return a < 0 ? Wet{{{lo, hi}, {}}} : Wet{{{0, lo}, {hi, 1}}};
}

Vec shear(Vec p, Vec v, Vec forward, Vec up, Anchor &anchor) {
    const Vec n = surface(p.x, p.y).normal(), side = unit(cross(n, forward)),
              along = cross(side, n);
    const float blend = clamp((.42f - length(v - n * dot(n, v))) / .29f, 0, 1);
    if (blend <= 0) {
        anchor = {};
        return {};
    }
    const Vec delta = anchor.loaded ? p - anchor.point : Vec{};
    const float x = clip(dot(delta, along), hill.material[0] / 32);
    const float y =
        clip(dot(delta, side), hill.material[1] * (.48f + 1.35f * abs(dot(up, side))) / 80);
    anchor = {p - along * x - side * y, true};
    return {32 * x, 80 * y, blend};
}

void traction(float x, float ds, Vec arm, Vec p, Vec v, Vec forward, Vec up, Vec slip,
              Wrench &wrench, float &load) {
    const Surface snow = surface(p.x, p.y);
    const Vec n = snow.normal();
    const float depth = max(0, (snow.z - p.z) * n.z);
    const float spring = 5626 * hill.material[2] * depth * (1 + 5 * depth);
    const float damping = 220.44f * min(1, 85 * depth);
    const float pressure = max(0, spring - damping * dot(v, n));
    if (pressure <= 0)
        return;
    const Vec side = unit(cross(n, forward));
    const float edge = dot(up, side);
    const Vec along = unit(cross(side, n) + side * (hill.sidecut * edge * x)),
              across = cross(n, along);
    const float grip = hill.material[1] * (.48f + 1.35f * abs(edge));
    const float longitudinal = dot(v, along), lateral = dot(v, across);
    float glide = hill.material[0] * tanhf(longitudinal / .2f), skid = grip * tanhf(lateral / .42f);
    if (slip.z > 0) {
        glide = mix(glide, clip(slip.x + 1.8f * longitudinal, hill.material[0]), slip.z);
        skid = mix(skid, clip(slip.y + 3.8f * lateral, grip), slip.z);
    }
    const Vec f = (n - along * glide - across * skid) * pressure * ds;
    wrench.force = wrench.force + f;
    wrench.torque = wrench.torque + cross(arm, f);
    load += ds * pressure;
}

Wrench ski_force(int index, Vec origin, Quat rotation, Vec linear, Vec omega) {
    const Vec forward = rotation.rotate({1, 0, 0}), up = rotation.rotate({0, 0, 1});
    Wrench result{};
    float load = 0;
    for (int side = 0; side < 2; ++side) {
        const float sign = 2 * side - 1;
        for (int j = 0; j < 62; ++j) {
            const Vec local = vec(hill.rail[j]).mirror(sign);
            const Vec delta = (vec(hill.rail[j + 1]) - vec(hill.rail[j])).mirror(sign);
            const Vec r0 = rotation.rotate(local), dr = rotation.rotate(delta), point = origin + r0;
            const Vec center = r0 + dr * .5f, v = linear + cross(omega, center);
            Anchor &anchor = anchors[index][side][j];
            Vec slip{};
            if (dot(v, v) < 1)
                slip = shear(origin + center, v, forward, up, anchor);
            else
                anchor = {};
            const float previous = load;
            // Split a rail at each piste join before integrating the wet intervals.
            float lo = 0;
            const int count = int(hill.n_pieces);
            for (int k = 1; k <= count; ++k) {
                float hi = 1;
                if (k < count) {
                    if (dr.x == 0)
                        continue;
                    const int boundary = dr.x > 0 ? k : count - k;
                    hi = (hill.pieces[boundary][0] - point.x) / dr.x;
                    if (hi <= lo || hi >= 1)
                        continue;
                }
                const Wet wet = immersed(gap(point + dr * lo), gap(point + dr * (.5f * (lo + hi))),
                                         gap(point + dr * hi));
                for (auto [a, b] : wet.part) {
                    if (b <= a)
                        continue;
                    const float middle = lo + .5f * (hi - lo) * (a + b),
                                half = .5f * (hi - lo) * (b - a);
                    const float ds = half * length(delta);
                    for (int node = -1; node <= 1; node += 2) {
                        const float u = middle + half * node / root(3);
                        const Vec r = r0 + dr * u;
                        traction(local.x + u * delta.x, ds, r, origin + r, linear + cross(omega, r),
                                 forward, up, slip, result, load);
                    }
                }
                lo = hi;
            }
            if (load <= previous)
                anchor = {};
        }
    }
    world.loads[index] = load;
    return result;
}

Wrench pole_force(int index, Vec origin, Quat rotation, Vec linear, Vec omega) {
    const Vec r = rotation.rotate({0, 0, .242f - hill.pole_length}), p = origin + r;
    const Surface snow = surface(p.x, p.y);
    const Vec n = snow.normal();
    const float depth = (snow.z - p.z) * n.z;
    world.loads[index - 1] = 0;
    if (depth <= 0)
        return {};
    const Vec v = linear + cross(omega, r);
    const float vn = dot(v, n);
    const Vec slide = v - n * vn;
    const float compression = 370 * depth + 2200 * max(0, depth - .052f);
    const float fn = max(0, hill.material[2] * compression - 7 * min(1, depth * 100) * vn);
    const Vec f = (n - slide * .32f / root(.04f + dot(slide, slide))) * fn;
    world.loads[index - 1] = fn;
    return {f, cross(r, f)};
}
} // namespace

API World *world_buffer() {
    return &world;
}
API Terrain *terrain_buffer() {
    return &hill;
}
API int terrain_size() {
    return sizeof(hill);
}
API void reset_snow() {
    __builtin_memset(anchors, 0, sizeof(anchors));
    world = {};
}
API float height(float x, float y) {
    return surface(x, y).z;
}
API float clearance(float x, float y, float z) {
    const Surface snow = surface(x, y);
    return (z - snow.z) * snow.normal().z;
}
API void apply_snow() {
    const Vec com = world.com[int(hill.ids[2])];
    for (int i = 0; i < 5; ++i) {
        const int b = int(hill.ids[i]);
        const Vec origin = world.ipos[b];
        const auto [omega, velocity] = world.velocity[b];
        const Vec linear = velocity + cross(omega, origin - com);
        if (i == 2)
            world.force[b] = {linear * (-hill.material[3] * length(linear)), {}};
        else if (i >= 3)
            world.force[b] = pole_force(i, origin, world.quat[b], linear, omega);
        else
            world.force[b] = ski_force(i, origin, world.quat[b], linear, omega);
    }
}
} // namespace ski
