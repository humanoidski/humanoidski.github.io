#include "policy.h"

namespace ski {
namespace {
int best(const float *values, int count) {
    int result = 0;
    for (int i = 1; i < count; ++i)
        if (values[i] > values[result])
            result = i;
    return result;
}

void frame(Controller &s) {
    const float scale = s.robot == G1 ? 1 : s.robot == T2 ? 1.12f : 1.36f;
    float input[192];
    copy<96>(input, s.current);
    int seen = 0;
    for (int i = 0; i < 96; ++i) {
        int count = 0;
        float sum = 0;
        for (int j = 0; j < 4; ++j) {
            const float z = image[4 * i + j];
            seen += z >= .28f && z <= 6;
            const float normalized = z / scale;
            if (normalized < .28f || normalized > 6)
                continue;
            sum += 1 / normalized;
            ++count;
        }
        const float reference = .582f + .020f * (i / 8);
        input[96 + i] = count ? clip((sum / count - reference) * 80, 6) : 0;
    }
    s.coverage = seen / 384.f;
    s.visibility = mix(s.visibility, s.coverage, 2.f / (s.tick + 1));
    s.valid = s.coverage > .65f;
    s.prior_bend = s.bend;
    s.prior_phase = s.visual[3];
    float bend = 0;
    int triples = 0;
    for (int i = 0; i < 96; ++i) {
        const float a = image[i], b = image[i + 128], c = image[i + 256];
        if (min(a, min(b, c)) <= .95f || max(a, max(b, c)) >= 4)
            continue;
        bend += clip(1 / a + 1 / c - 2 * (1 / b), .026f);
        ++triples;
    }
    s.bend = triples >= 48 ? bend / triples : 0;
    copy<96>(s.current, input + 96);
    const auto &w = weights;
    float a[128], b[64];
    dense<silu>(w.vision_encoder_0_weight, w.vision_encoder_0_bias, input, a);
    dense<silu>(w.vision_encoder_2_weight, w.vision_encoder_2_bias, a, b);
    dense<tanh>(w.vision_encoder_4_weight, w.vision_encoder_4_bias, b, s.code);
    dense(w.vision_readout_weight, w.vision_readout_bias, s.code, s.visual);
    if (!s.valid)
        for (float &x : s.code)
            x = 0;
    if (s.tick == 1 && s.on_wall) {
        float difference = 0;
        int pairs = 0;
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 4; ++j) {
                const float l = image[32 * i + j], r = image[32 * i + 31 - j];
                if (min(l, r) < .28f || max(l, r) > 6)
                    continue;
                difference += r - l;
                ++pairs;
            }
        s.on_wall = s.valid && pairs >= 4 && difference * (s.start.y < 0 ? -1 : 1) > .045f * pairs;
        if (s.on_wall)
            s.committed = s.tick;
    }
}

void technique(Controller &s) {
    float x[7], a[48], b[32], logits[5];
    x[0] = (atan2f(-s.start.x, s.start.z) - .125f) * 45;
    for (int i = 0; i < 6; ++i)
        x[1 + i] = (s.imu[i] / 6) * (i < 3 ? 20 : 1);
    const auto &w = weights;
    dense<silu>(w.technique_0_weight, w.technique_0_bias, x, a);
    dense<silu>(w.technique_2_weight, w.technique_2_bias, a, b);
    dense(w.technique_4_weight, w.technique_4_bias, b, logits);
    const int style = best(logits, 5);
    s.fast = style == 4;
    if (style < 3 && !s.on_wall)
        s.mode = 2 * style + s.right;
}

int choose(Controller &s) {
    const auto &w = weights;
    float x[44], a[64], b[48], logits[8];
    copy<32>(x, s.code);
    for (int i = 0; i < 6; ++i)
        x[32 + i] = s.imu[i] / (s.tick + 1);
    const float extra[] = {s.visibility, s.bend,        s.prior_bend,
                           s.visual[3],  s.prior_phase, s.coverage};
    copy<6>(x + 38, extra);
    dense<silu>(w.outcomes_0_weight, w.outcomes_0_bias, x, a);
    dense<silu>(w.outcomes_2_weight, w.outcomes_2_bias, a, b);
    dense(w.outcomes_4_weight, w.outcomes_4_bias, b, logits);
    float low = 1;
    for (int i = 0; i < 8; ++i) {
        s.utility[i] = sigmoid(logits[i]);
        low = min(low, s.utility[i]);
    }
    if (s.request >= 0)
        return s.request;
    const int favorite = best(s.utility, 8);
    const float high = s.utility[favorite];
    if (high < .5f) {
        const int upright = best(s.utility, 4);
        return s.utility[upright] >= high - .10f ? upright : favorite;
    }
    const float temperature = .065f + .19f * max(0, high - low - .10f);
    float scores[8];
    for (int i = 0; i < 8; ++i)
        scores[i] = s.utility[i] >= .5f ? s.utility[i] + temperature * draws[i] : -1e20f;
    return best(scores, 8);
}
} // namespace

void perceive(Controller &s, const Reading &r) {
    const float imu[] = {r.gyro.x, r.gyro.y, r.gyro.z, r.accel.x, r.accel.y, r.accel.z};
    for (int i = 0; i < 6; ++i)
        s.imu[i] += imu[i];
    // Even ticks expose a frame. Only the next odd tick can use it.
    if (s.tick % 2 == 0)
        return;
    frame(s);
    if (s.tick < 5 || s.coast)
        return;
    if (s.tick == 5)
        technique(s);
    if (s.mode == wait && s.valid && s.jump < 0 && !s.on_wall) {
        const float shift = s.visual[best(s.visual, 3)];
        float p[3], sum = 0;
        for (int i = 0; i < 3; ++i) {
            p[i] = expf(s.visual[i] - shift);
            sum += p[i];
        }
        if (!s.fast && p[1] / sum > .65f)
            s.mode = 6 + s.right;
        if (s.fast && p[2] / sum >= .85f && s.bend >= .0035f && s.bend + s.prior_bend >= .0044f &&
            s.visual[3] >= -.85f && s.visual[3] < 3) {
            s.jump = choose(s);
            s.mode = air + s.jump;
        }
    }
    if (s.committed < 0 && s.mode != wait)
        s.committed = s.tick;
}
} // namespace ski
