#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <vector>

#ifndef TINYML_EXPORT_BOTH
#define TINYML_EXPORT_BOTH
#endif

#include "sensor_pipeline.h"
#include "tinyml_classifier.h"

namespace {

std::uint8_t sensirion_crc(std::uint16_t word) {
    const std::uint8_t buf[2] = {
        static_cast<std::uint8_t>((word >> 8U) & 0xFFU),
        static_cast<std::uint8_t>(word & 0xFFU),
    };
    return telemetry_crc8(buf, 2U);
}

void encode_word(std::uint8_t* dst, std::uint16_t word) {
    dst[0] = static_cast<std::uint8_t>((word >> 8U) & 0xFFU);
    dst[1] = static_cast<std::uint8_t>(word & 0xFFU);
    dst[2] = sensirion_crc(word);
}

struct MockBus {
    std::uint8_t* active_rx = nullptr;
    std::uint16_t voc_raw = 30300U;
    std::uint16_t nox_raw = 17500U;
    std::vector<telemetry_state_t> emitted_states;

    static bool write_dma(void* ctx,
                          std::uint8_t dev_addr,
                          const std::uint8_t* tx,
                          std::size_t len) {
        (void)ctx;
        (void)dev_addr;
        (void)tx;
        return len > 0U;
    }

    static bool read_dma(void* ctx,
                         std::uint8_t dev_addr,
                         std::uint8_t* rx,
                         std::size_t len) {
        auto* self = static_cast<MockBus*>(ctx);
        self->active_rx = rx;
        if (dev_addr == SENSOR_ADDR_SHT45) {
            assert(len == 6U);
            encode_word(&rx[0], 30000U);  // ~35.1 C
            encode_word(&rx[3], 42000U);  // ~74.1 % RH
            return true;
        }
        if (dev_addr == SENSOR_ADDR_SGP41) {
            if (len == 3U) {
                encode_word(&rx[0], self->voc_raw);
                return true;
            }
            if (len == 6U) {
                encode_word(&rx[0], self->voc_raw);
                encode_word(&rx[3], self->nox_raw);
                return true;
            }
        }
        return false;
    }

    static void send_frame(void* ctx, const std::uint8_t frame[TELEMETRY_FRAME_SIZE_BYTES]) {
        auto* self = static_cast<MockBus*>(ctx);
        std::uint8_t seq = 0U;
        telemetry_state_t st = TELEMETRY_STATE_NORMAL;
        assert(telemetry_unpack_frame(frame, &seq, &st) == 1);
        self->emitted_states.push_back(st);
    }
};

void test_feature_extraction_and_sanity_cases() {
    edge_ai::StaticRingBuffer<env_sample_t, 32U> rb;
    const std::uint16_t vocs[6] = {30290U, 30300U, 30310U, 30320U, 30330U, 30340U};
    const std::uint16_t noxs[6] = {17490U, 17492U, 17494U, 17496U, 17498U, 17500U};
    for (int i = 0; i < 6; ++i) {
        rb.push({31.7f, 71.0f + (0.1f * static_cast<float>(i)), vocs[i], noxs[i]});
    }

    env_sample_t latest{};
    assert(rb.at(rb.size() - 1U, latest));
    const auto feats = edge_ai::tinyml::extract_features(rb, latest, 50.0f, 30290.0f);
    assert(std::fabs(feats[0] - 50.0f) < 1e-3f);
    assert(std::fabs(feats[1] - 10.0f) < 1e-3f);
    assert(feats[2] > 0.0f && feats[2] < 55.0f);
    assert(std::fabs(feats[3] - 10.0f) < 1e-3f);
    assert(std::fabs(feats[4] - 0.5f) < 1e-2f);

    const std::array<float, 5> steady{85.0f, 10.0f, 90.0f, 5.0f, 0.2f};
    const std::array<float, 5> drop_spike{-1200.0f, -900.0f, 800.0f, 0.0f, 0.0f};
    const std::array<float, 5> rise_spike{1200.0f, 900.0f, 800.0f, 0.0f, 0.0f};

    const auto f32_steady = edge_ai::tinyml::infer_float32(steady);
    const auto i8_steady = edge_ai::tinyml::infer_int8(steady);
    assert(f32_steady.state == TELEMETRY_STATE_NORMAL);
    assert(i8_steady.state == TELEMETRY_STATE_NORMAL);

    const auto f32_drop = edge_ai::tinyml::infer_float32(drop_spike);
    const auto i8_drop = edge_ai::tinyml::infer_int8(drop_spike);
    assert(f32_drop.state == TELEMETRY_STATE_ANOMALY);
    assert(i8_drop.state == TELEMETRY_STATE_ANOMALY);

    const auto f32_rise = edge_ai::tinyml::infer_float32(rise_spike);
    const auto i8_rise = edge_ai::tinyml::infer_int8(rise_spike);
    assert(f32_rise.state == TELEMETRY_STATE_ANOMALY);
    assert(i8_rise.state == TELEMETRY_STATE_ANOMALY);
}

void test_diurnal_drift_zero_false_alarms() {
    edge_ai::EwmaBaselineFilter ewma(0.05f, 20U);
    edge_ai::StaticRingBuffer<env_sample_t, 32U> rb;

    int false_alarms_f32 = 0;
    int false_alarms_i8 = 0;
    for (int t = 0; t < 150; ++t) {
        const float voc_f = 30500.0f + (18.0f * static_cast<float>(t));
        const env_sample_t s{
            28.0f + (0.01f * static_cast<float>(t)),
            60.0f + (0.02f * static_cast<float>(t)),
            static_cast<std::uint16_t>(voc_f),
            17500U,
        };
        rb.push(s);
        const float res = ewma.update(static_cast<float>(s.sgp41_voc_raw));
        if (ewma.is_warmed_up()) {
            const auto feats = edge_ai::tinyml::extract_features(rb, s, res, ewma.baseline());
            if (edge_ai::tinyml::infer_float32(feats).state == TELEMETRY_STATE_ANOMALY) {
                ++false_alarms_f32;
            }
            if (edge_ai::tinyml::infer_int8(feats).state == TELEMETRY_STATE_ANOMALY) {
                ++false_alarms_i8;
            }
        }
    }
    assert(false_alarms_f32 == 0);
    assert(false_alarms_i8 == 0);

    // Sudden VOC drop (-1200 ticks) right after drift must trigger ANOMALY in both models
    const env_sample_t spike{30.0f, 63.0f, static_cast<std::uint16_t>(30500U + (18U * 150U) - 1200U), 17500U};
    rb.push(spike);
    const float res_spike = ewma.update(static_cast<float>(spike.sgp41_voc_raw));
    const auto feats_spike = edge_ai::tinyml::extract_features(rb, spike, res_spike, ewma.baseline());
    assert(edge_ai::tinyml::infer_float32(feats_spike).state == TELEMETRY_STATE_ANOMALY);
    assert(edge_ai::tinyml::infer_int8(feats_spike).state == TELEMETRY_STATE_ANOMALY);
}

void test_sensor_pipeline_classify_hook() {
    MockBus bus;
    edge_ai::SensorPipeline<32U>* pipeline_ptr = nullptr;

    struct HookCtx {
        MockBus* bus = nullptr;
        edge_ai::SensorPipeline<32U>** pp = nullptr;
    } hook{&bus, &pipeline_ptr};

    edge_ai::PlatformOps ops{};
    ops.ctx = &bus;
    ops.i2c_write_dma = MockBus::write_dma;
    ops.i2c_read_dma = MockBus::read_dma;
    ops.uart_send_frame = MockBus::send_frame;
    ops.classify_fn = [](void* raw_ctx, const env_sample_t& sample, float res, bool warmed_up) {
        auto* ctx = static_cast<MockBus*>(raw_ctx);
        (void)ctx;
        if (!warmed_up) {
            return TELEMETRY_STATE_CALIBRATING;
        }
        // Standalone check using default threshold-free INT8 classifier via ring buffer length=1 fallback
        edge_ai::StaticRingBuffer<env_sample_t, 1U> single_rb;
        single_rb.push(sample);
        const float baseline = static_cast<float>(sample.sgp41_voc_raw) - res;
        const auto feats = edge_ai::tinyml::extract_features(single_rb, sample, res, baseline);
        return edge_ai::tinyml::classify(feats).state;
    };

    edge_ai::PipelineConfig cfg{};
    cfg.sample_period_ms = 1000U;
    cfg.conditioning_cycles = 10U;
    cfg.ewma_warmup_samples = 20U;

    edge_ai::SensorPipeline<32U> fsm(ops, cfg);
    pipeline_ptr = &fsm;
    (void)hook;
    fsm.reset(0U);

    auto run_cycle = [&](std::uint32_t& now_ms) {
        fsm.trigger_sample(now_ms);
        now_ms += 1U;
        fsm.on_i2c_tx_done(now_ms);
        now_ms += 10U;
        fsm.on_tick(now_ms);
        now_ms += 1U;
        fsm.on_i2c_rx_done(now_ms);
        now_ms += 1U;
        fsm.on_i2c_tx_done(now_ms);
        now_ms += 50U;
        fsm.on_tick(now_ms);
        now_ms += 1U;
        fsm.on_i2c_rx_done(now_ms);
        now_ms += 1000U;
        fsm.on_tick(now_ms);
    };

    std::uint32_t t = 0U;
    // 19 cycles warmup -> CALIBRATING, cycle 20 -> NORMAL
    for (int i = 0; i < 20; ++i) {
        bus.voc_raw = static_cast<std::uint16_t>(30300 + (i * 5));
        run_cycle(t);
    }
    assert(bus.emitted_states.size() == 20U);
    assert(bus.emitted_states[18] == TELEMETRY_STATE_CALIBRATING);
    assert(bus.emitted_states[19] == TELEMETRY_STATE_NORMAL);

    // Inject sharp VOC drop -> ANOMALY
    bus.voc_raw = 28500U;
    run_cycle(t);
    assert(bus.emitted_states.back() == TELEMETRY_STATE_ANOMALY);
}

}  // namespace

int main() {
    test_feature_extraction_and_sanity_cases();
    test_diurnal_drift_zero_false_alarms();
    test_sensor_pipeline_classify_hook();
    std::cout << "ALL_TINYML_TESTS_PASSED\n";
    return 0;
}
