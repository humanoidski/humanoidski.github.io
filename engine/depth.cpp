#include "simulation.h"

namespace ski {
float image[576];

namespace {
constexpr float far_range = 6;
constexpr float miss = 7;

float piste(Vec o, Vec d) {
    float hit = miss;
    for (int i = 0; i < int(hill.n_pieces); ++i) {
        const auto &[start, z, grade, k] = hill.pieces[i];
        const float dx = o.x - start;
        const float a = .5f * k * d.x * d.x, b = (grade + k * dx) * d.x - d.z,
                    c = z + dx * (grade + .5f * k * dx) - o.z;
        const float disc = b * b - 4 * a * c;
        if (disc < 0)
            continue;
        const float q = -.5f * (b + __builtin_copysignf(root(disc), b));
        const float lo = i > 0 ? start : -1e8f;
        const float hi = i + 1 < int(hill.n_pieces) ? hill.pieces[i + 1][0] : 1e8f;
        auto test = [&](float t) {
            const float x = o.x + t * d.x;
            if (t > 0 && t < hit && x >= lo && x < hi)
                hit = t;
        };
        if (abs(q) > 1e-9f)
            test(c / q);
        if (abs(a) > 1e-9f)
            test(q / a);
    }
    return hit;
}

float moguls(Vec o, Vec d) {
    const auto &p = hill.pieces[0];
    const auto &b = hill.bumps;
    const float closing = p[2] * d.x - d.z;
    const float rate =
        closing + pi * b[0] * ((1 + .21f * pi) * abs(d.x) / b[1] + .84f * abs(d.y) / b[2]);
    if (rate <= 0)
        return miss;
    const float first = o.z - p[1] - p[2] * (o.x - p[0]) - b[0];
    if (first > 0 && closing <= 0)
        return miss;
    float t = first > 0 ? first / closing : 0;
    for (int i = 0; i < 48 && t <= far_range; ++i) {
        const float delta = -gap(o + d * t);
        if (delta < .00002f)
            return t;
        t += delta / rate;
    }
    return miss;
}

float halfpipe(Vec o, Vec d) {
    float lo = 0;
    for (int i = 1; i <= 48; ++i) {
        float hi = far_range * i / 48;
        if (gap(o + d * hi) >= 0) {
            for (int j = 0; j < 12; ++j) {
                const float mid = .5f * (lo + hi);
                if (gap(o + d * mid) < 0)
                    lo = mid;
                else
                    hi = mid;
            }
            return hi;
        }
        lo = hi;
    }
    return miss;
}

struct Capsule {
    Vec center, axis;
    float r, h;

    float intersect(Vec ray, float hit) const {
        const float b = dot(center, ray), d = dot(center, center);
        if (b + h + r < 0 || d - b * b > (r + h) * (r + h))
            return hit;
        const float u = dot(axis, ray), v = dot(axis, center);
        const float a = 1 - u * u, along = b - u * v,
                    disc = along * along - a * (d - v * v - r * r);
        if (a > 1e-7f && disc >= 0) {
            const float t = (along - root(disc)) / a;
            if (t > 0 && abs(t * u - v) <= h)
                return min(hit, t);
        }
        for (int sign = -1; sign <= 1; sign += 2) {
            const Vec point = center + axis * (sign * h);
            const float proj = dot(ray, point), delta = proj * proj - dot(point, point) + r * r;
            if (delta < 0)
                continue;
            const float t = proj - root(delta);
            if (t > 0)
                hit = min(hit, t);
        }
        return hit;
    }
};

float ski_hit(Vec o, Vec d, float hit) {
    // Cull in the ski frame, then intersect the actual upturned tip triangles.
    float near = 0, far = hit;
    auto slab = [&](float p, float dir, float lo, float hi) {
        if (abs(dir) < 1e-9f)
            return p >= lo && p <= hi;
        const float a = (lo - p) / dir, b = (hi - p) / dir;
        near = max(near, min(a, b));
        far = min(far, max(a, b));
        return near <= far;
    };
    if (!slab(o.z, d.z, -.013f, .058f) || !slab(o.y, d.y, -.052f, .052f) ||
        !slab(o.x, d.x, -.721f, .721f))
        return hit;
    for (const auto &triangle : hill.triangles) {
        const Vec a = vec(triangle[0]), e = vec(triangle[1]) - a, f = vec(triangle[2]) - a;
        const Vec p = cross(d, f), v = o - a;
        const float denom = dot(e, p);
        if (abs(denom) < 1e-10f)
            continue;
        const float u = dot(v, p) / denom;
        if (u < 0 || u > 1)
            continue;
        const Vec q = cross(v, e);
        const float w = dot(d, q) / denom;
        if (w < 0 || u + w > 1)
            continue;
        const float t = dot(f, q) / denom;
        if (t > 0)
            hit = min(t, hit);
    }
    return hit;
}
} // namespace

API float *depth_buffer() {
    return image;
}
API void capture() {
    const int id = int(hill.camera);
    const Quat rotation = world.quat[id];
    const Vec origin = world.pos[id] + rotation.rotate(vec(hill.offset));
    Capsule links[20];
    for (int i = 0; i < int(hill.n_capsules); ++i) {
        const float *p = hill.capsules[i];
        const int body = int(p[0]);
        const Quat r = world.quat[body];
        links[i] = {world.pos[body] + r.rotate(vec(p + 1)) - origin, r.rotate(vec(p + 4)), p[7],
                    p[8]};
    }
    for (int i = 0; i < 576; ++i) {
        const Vec d = rotation.rotate(vec(hill.rays[i]));
        const float z = hill.pipe[1] > 0    ? halfpipe(origin, d)
                        : hill.bumps[0] > 0 ? moguls(origin, d)
                                            : piste(origin, d);
        const float norm = length(d);
        const Vec ray = d / norm;
        float hit = z * norm;
        for (int j = 0; j < int(hill.n_capsules); ++j)
            hit = links[j].intersect(ray, hit);
        for (int j = 0; j < 2; ++j) {
            const int ski = int(hill.ids[j]);
            const Quat inv = world.quat[ski].inverse();
            hit = ski_hit(inv.rotate(origin - world.pos[ski]), inv.rotate(ray), hit);
        }
        const float value = hit / norm;
        image[i] = value >= .28f && value <= far_range ? value : 0;
    }
}
} // namespace ski
