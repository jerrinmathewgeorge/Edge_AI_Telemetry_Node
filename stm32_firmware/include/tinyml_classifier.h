#ifndef TINYML_CLASSIFIER_H
#define TINYML_CLASSIFIER_H

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "ring_buffer.h"
#include "telemetry_protocol.h"
#include "tinyml_model_weights.h"

namespace edge_ai::tinyml {

struct InferenceResult {
    telemetry_state_t state = TELEMETRY_STATE_NORMAL;
    float anomaly_probability = 0.0f;
};

namespace detail {

constexpr std::size_t kWindowSize = 5U;
constexpr float kInputClamp = 8.0f;

static_assert(weights::kNumFeatures == 5U, "Expected 5 input features");
static_assert(weights::kNumClasses == 2U, "Expected binary classification outputs");

constexpr std::size_t kActiveParamBytes =
    sizeof(weights::kFeatureMean) + sizeof(weights::kFeatureInvStd) +
    sizeof(weights::kBias1) + sizeof(weights::kBias2) + sizeof(weights::kBias3) +
#if TINYML_USE_INT8 && !defined(TINYML_EXPORT_BOTH)
    sizeof(weights::kW1Int8) + sizeof(weights::kW2Int8) + sizeof(weights::kW3Int8) +
    (3U * sizeof(float));
#elif !TINYML_USE_INT8 && !defined(TINYML_EXPORT_BOTH)
    sizeof(weights::kW1Float32) + sizeof(weights::kW2Float32) + sizeof(weights::kW3Float32);
#else
    sizeof(weights::kW1Int8) + sizeof(weights::kW2Int8) + sizeof(weights::kW3Int8) +
    (3U * sizeof(float)) +
    sizeof(weights::kW1Float32) + sizeof(weights::kW2Float32) + sizeof(weights::kW3Float32);
#endif

constexpr std::size_t kMaxScratchRamBytes =
    sizeof(std::array<float, weights::kNumFeatures>) +
    sizeof(std::array<float, weights::kHidden1>) +
    sizeof(std::array<float, weights::kHidden2>) +
    sizeof(std::array<float, weights::kNumClasses>) +
    sizeof(std::array<std::int8_t, weights::kHidden1>);

static_assert(kActiveParamBytes < TELEMETRY_MAX_MODEL_FLASH_BYTES,
              "TinyML weights exceed 15 KB Flash budget");
static_assert(kMaxScratchRamBytes < TELEMETRY_MAX_MODEL_RAM_BYTES,
              "TinyML scratch exceeds 2 KB RAM budget");

inline float clamp_f32(float x, float lo, float hi) noexcept {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

inline std::array<float, weights::kNumFeatures> normalize_and_clamp(
    const std::array<float, weights::kNumFeatures> &features) noexcept {
    std::array<float, weights::kNumFeatures> z{};
    for (std::size_t i = 0U; i < weights::kNumFeatures; ++i) {
        const float raw_z = (features[i] - weights::kFeatureMean[i]) * weights::kFeatureInvStd[i];
        z[i] = clamp_f32(raw_z, -kInputClamp, kInputClamp);
    }
    return z;
}

inline InferenceResult logits_to_result(const std::array<float, weights::kNumClasses> &logits) noexcept {
    const float diff = clamp_f32(logits[1] - logits[0], -20.0f, 20.0f);
    const float prob = 1.0f / (1.0f + std::expf(-diff));
    const telemetry_state_t state =
        (logits[1] > logits[0]) ? TELEMETRY_STATE_ANOMALY : TELEMETRY_STATE_NORMAL;
    return {state, prob};
}

#if !TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
template <std::size_t InDim, std::size_t OutDim>
inline void dense_f32_layer(const std::array<float, InDim> &in,
                            const float *w,
                            const float *b,
                            bool apply_relu,
                            std::array<float, OutDim> &out) noexcept {
    for (std::size_t o = 0U; o < OutDim; ++o) {
        float acc = b[o];
        const std::size_t row_off = o * InDim;
        for (std::size_t i = 0U; i < InDim; ++i) {
            acc += w[row_off + i] * in[i];
        }
        out[o] = (apply_relu && acc < 0.0f) ? 0.0f : acc;
    }
}
#endif

#if TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
inline std::int8_t round_clip_i8(float scaled) noexcept {
    const float clamped = clamp_f32(scaled, -127.0f, 127.0f);
    return static_cast<std::int8_t>((clamped >= 0.0f) ? (clamped + 0.5f) : (clamped - 0.5f));
}

template <std::size_t InDim, std::size_t OutDim>
inline void dense_i8_layer(const std::array<float, InDim> &in,
                           const std::int8_t *w_i8,
                           float w_scale,
                           const float *b,
                           bool apply_relu,
                           std::array<float, OutDim> &out) noexcept {
    float max_abs = 0.0f;
    for (std::size_t i = 0U; i < InDim; ++i) {
        const float mag = std::fabs(in[i]);
        if (mag > max_abs) {
            max_abs = mag;
        }
    }
    const float x_scale = (max_abs > 1e-8f) ? (max_abs / 127.0f) : (1.0f / 127.0f);
    const float inv_x_scale = 1.0f / x_scale;

    std::array<std::int8_t, InDim> q_in{};
    for (std::size_t i = 0U; i < InDim; ++i) {
        q_in[i] = round_clip_i8(in[i] * inv_x_scale);
    }

    const float combined_scale = w_scale * x_scale;
    for (std::size_t o = 0U; o < OutDim; ++o) {
        std::int32_t acc = 0;
        const std::size_t row_off = o * InDim;
        for (std::size_t i = 0U; i < InDim; ++i) {
            acc += static_cast<std::int32_t>(w_i8[row_off + i]) *
                   static_cast<std::int32_t>(q_in[i]);
        }
        const float y = (static_cast<float>(acc) * combined_scale) + b[o];
        out[o] = (apply_relu && y < 0.0f) ? 0.0f : y;
    }
}
#endif

}  // namespace detail

/**
 * @brief Extract the 5 drift-invariant environmental features from static SRAM history.
 */
template <std::size_t RingCapacity>
inline std::array<float, weights::kNumFeatures> extract_features(
    const StaticRingBuffer<env_sample_t, RingCapacity> &rb,
    const env_sample_t &sample,
    float voc_residual,
    float ewma_baseline) noexcept {
    if (rb.empty()) {
        return {voc_residual, 0.0f, std::fabs(voc_residual), 0.0f, 0.0f};
    }

    const std::size_t sz = rb.size();
    float voc_delta_1s = 0.0f;
    if (sz >= 2U) {
        env_sample_t prev{};
        if (rb.at(sz - 2U, prev)) {
            voc_delta_1s = static_cast<float>(sample.sgp41_voc_raw) -
                           static_cast<float>(prev.sgp41_voc_raw);
        }
    }

    const std::size_t win = (sz < detail::kWindowSize) ? sz : detail::kWindowSize;
    float sq_sum = 0.0f;
    for (std::size_t i = 0U; i < win; ++i) {
        env_sample_t item{};
        if (rb.at(sz - 1U - i, item)) {
            const float diff = static_cast<float>(item.sgp41_voc_raw) - ewma_baseline;
            sq_sum += diff * diff;
        }
    }
    const float voc_window_rms = std::sqrtf(sq_sum / static_cast<float>(win));

    const std::size_t back_k = ((sz - 1U) < detail::kWindowSize) ? (sz - 1U) : detail::kWindowSize;
    float nox_delta_5s = 0.0f;
    float rh_delta_5s = 0.0f;
    env_sample_t prev_k{};
    if (rb.at(sz - 1U - back_k, prev_k)) {
        nox_delta_5s = static_cast<float>(sample.sgp41_nox_raw) -
                       static_cast<float>(prev_k.sgp41_nox_raw);
        rh_delta_5s = sample.rel_humidity_pct - prev_k.rel_humidity_pct;
    }

    return {voc_residual, voc_delta_1s, voc_window_rms, nox_delta_5s, rh_delta_5s};
}

#if !TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
inline InferenceResult infer_float32(
    const std::array<float, weights::kNumFeatures> &features) noexcept {
    const auto x = detail::normalize_and_clamp(features);
    std::array<float, weights::kHidden1> h1{};
    std::array<float, weights::kHidden2> h2{};
    std::array<float, weights::kNumClasses> logits{};

    detail::dense_f32_layer<weights::kNumFeatures, weights::kHidden1>(
        x, weights::kW1Float32, weights::kBias1, true, h1);
    detail::dense_f32_layer<weights::kHidden1, weights::kHidden2>(
        h1, weights::kW2Float32, weights::kBias2, true, h2);
    detail::dense_f32_layer<weights::kHidden2, weights::kNumClasses>(
        h2, weights::kW3Float32, weights::kBias3, false, logits);

    return detail::logits_to_result(logits);
}
#endif

#if TINYML_USE_INT8 || defined(TINYML_EXPORT_BOTH)
inline InferenceResult infer_int8(
    const std::array<float, weights::kNumFeatures> &features) noexcept {
    const auto x = detail::normalize_and_clamp(features);
    std::array<float, weights::kHidden1> h1{};
    std::array<float, weights::kHidden2> h2{};
    std::array<float, weights::kNumClasses> logits{};

    detail::dense_i8_layer<weights::kNumFeatures, weights::kHidden1>(
        x, weights::kW1Int8, weights::kW1Scale, weights::kBias1, true, h1);
    detail::dense_i8_layer<weights::kHidden1, weights::kHidden2>(
        h1, weights::kW2Int8, weights::kW2Scale, weights::kBias2, true, h2);
    detail::dense_i8_layer<weights::kHidden2, weights::kNumClasses>(
        h2, weights::kW3Int8, weights::kW3Scale, weights::kBias3, false, logits);

    return detail::logits_to_result(logits);
}
#endif

inline InferenceResult classify(
    const std::array<float, weights::kNumFeatures> &features) noexcept {
#if TINYML_USE_INT8
    return infer_int8(features);
#else
    return infer_float32(features);
#endif
}

}  // namespace edge_ai::tinyml

#endif /* TINYML_CLASSIFIER_H */
