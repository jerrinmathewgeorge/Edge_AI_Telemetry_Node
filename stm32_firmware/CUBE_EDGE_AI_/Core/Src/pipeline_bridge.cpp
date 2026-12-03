#include "pipeline_bridge.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "sensor_pipeline.h"
#include "tinyml_classifier.h"

namespace {

constexpr std::size_t kRingCapacity = 32U;

struct FixedX100 {
    const char *sign;
    unsigned long whole;
    unsigned long frac;
};

using PipelineType = edge_ai::SensorPipeline<kRingCapacity>;

struct BridgeContext {
    I2C_HandleTypeDef *hi2c = nullptr;
    UART_HandleTypeDef *huart_esp = nullptr;
    UART_HandleTypeDef *huart_dbg = nullptr;
    const PipelineType *pipeline = nullptr;
    std::uint32_t cycles_per_us = 72U;
    std::uint32_t last_rx_cycles = 0U;
    std::uint32_t last_ml_cycles = 0U;
    std::uint32_t max_ml_cycles = 0U;
    std::uint8_t last_anom_pct = 0U;
    bool frame_emitted = false;
    std::uint8_t last_frame[TELEMETRY_FRAME_SIZE_BYTES]{};
};

BridgeContext g_bridge{};

/* ISR-to-main-loop latches so HAL DMA/I2C interrupts never block on UART TX or race FSM state. */
volatile std::uint8_t g_irq_tx_done = 0U;
volatile std::uint32_t g_irq_tx_ms = 0U;
volatile std::uint8_t g_irq_rx_done = 0U;
volatile std::uint32_t g_irq_rx_ms = 0U;
volatile std::uint8_t g_irq_err = 0U;
volatile std::uint32_t g_irq_err_ms = 0U;

FixedX100 to_fixed_x100(float value) noexcept {
    if (!std::isfinite(value)) {
        return {"", 0UL, 0UL};
    }
    const bool neg = (value < 0.0f);
    const float mag = neg ? -value : value;
    const unsigned long scaled = static_cast<unsigned long>((mag * 100.0f) + 0.5f);
    return {neg ? "-" : "", scaled / 100UL, scaled % 100UL};
}

const char *state_label(telemetry_state_t state,
                        std::uint32_t cond_done,
                        std::uint32_t cond_target) noexcept {
    switch (state) {
        case TELEMETRY_STATE_NORMAL:
            return "NORMAL";
        case TELEMETRY_STATE_ANOMALY:
            return "ANOMALY";
        case TELEMETRY_STATE_CALIBRATING:
            return (cond_done < cond_target) ? "COND" : "WARMUP";
        case TELEMETRY_STATE_SENSOR_FAULT:
        default:
            return "FAULT";
    }
}

bool hal_i2c_write_dma(void *ctx,
                       std::uint8_t dev_addr_7bit,
                       const std::uint8_t *tx,
                       std::size_t len) noexcept {
    auto *bridge = static_cast<BridgeContext *>(ctx);
    if (bridge == nullptr || bridge->hi2c == nullptr || tx == nullptr || len == 0U) {
        return false;
    }
    const std::uint16_t addr_8bit = static_cast<std::uint16_t>(dev_addr_7bit) << 1U;
    return HAL_I2C_Master_Transmit_DMA(bridge->hi2c,
                                       addr_8bit,
                                       const_cast<std::uint8_t *>(tx),
                                       static_cast<std::uint16_t>(len)) == HAL_OK;
}

bool hal_i2c_read_dma(void *ctx,
                      std::uint8_t dev_addr_7bit,
                      std::uint8_t *rx,
                      std::size_t len) noexcept {
    auto *bridge = static_cast<BridgeContext *>(ctx);
    if (bridge == nullptr || bridge->hi2c == nullptr || rx == nullptr || len == 0U) {
        return false;
    }
    const std::uint16_t addr_8bit = static_cast<std::uint16_t>(dev_addr_7bit) << 1U;
    return HAL_I2C_Master_Receive_DMA(bridge->hi2c,
                                      addr_8bit,
                                      rx,
                                      static_cast<std::uint16_t>(len)) == HAL_OK;
}

void hal_uart_send_frame(void *ctx, const std::uint8_t frame[TELEMETRY_FRAME_SIZE_BYTES]) noexcept {
    auto *bridge = static_cast<BridgeContext *>(ctx);
    if (bridge == nullptr || frame == nullptr) {
        return;
    }
    if (bridge->huart_esp != nullptr) {
        HAL_UART_Transmit(bridge->huart_esp,
                          const_cast<std::uint8_t *>(frame),
                          TELEMETRY_FRAME_SIZE_BYTES,
                          20U);
    }
    std::memcpy(bridge->last_frame, frame, TELEMETRY_FRAME_SIZE_BYTES);
    bridge->frame_emitted = true;
}

void dbg_print(const char *msg) noexcept {
    if (g_bridge.huart_dbg == nullptr || msg == nullptr) {
        return;
    }
    HAL_UART_Transmit(g_bridge.huart_dbg,
                      reinterpret_cast<uint8_t *>(const_cast<char *>(msg)),
                      static_cast<uint16_t>(std::strlen(msg)),
                      100U);
}

void enable_dwt_cycle_counter() noexcept {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const std::uint32_t hclk_hz = HAL_RCC_GetHCLKFreq();
    g_bridge.cycles_per_us = (hclk_hz >= 1000000U) ? (hclk_hz / 1000000U) : 1U;
}

void dwt_delay_us(std::uint32_t us) noexcept {
    const std::uint32_t ticks = us * g_bridge.cycles_per_us;
    const std::uint32_t start = DWT->CYCCNT;
    while (static_cast<std::uint32_t>(DWT->CYCCNT - start) < ticks) {
    }
}

void recover_i2c_bus(I2C_HandleTypeDef *hi2c) noexcept {
    if (hi2c == nullptr) {
        return;
    }

    if (hi2c->hdmatx != nullptr) {
        (void)HAL_DMA_Abort(hi2c->hdmatx);
    }
    if (hi2c->hdmarx != nullptr) {
        (void)HAL_DMA_Abort(hi2c->hdmarx);
    }

    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_irq_tx_done = 0U;
    g_irq_rx_done = 0U;
    g_irq_err = 0U;
    __set_PRIMASK(primask);

    (void)HAL_I2C_DeInit(hi2c);

    if (hi2c->Instance == I2C1) {
        __HAL_RCC_I2C1_FORCE_RESET();
        __HAL_RCC_I2C1_RELEASE_RESET();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        /* Clock SCL (PA15) 9 times to release any sensor left holding SDA low. */
        GPIO_InitTypeDef scl_gpio{};
        scl_gpio.Pin = GPIO_PIN_15;
        scl_gpio.Mode = GPIO_MODE_OUTPUT_OD;
        scl_gpio.Pull = GPIO_NOPULL;
        scl_gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &scl_gpio);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
        dwt_delay_us(5U);
        for (int pulse = 0; pulse < 9; ++pulse) {
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
            dwt_delay_us(5U);
            HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
            dwt_delay_us(5U);
        }
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_15);
    }

    if (HAL_I2C_Init(hi2c) == HAL_OK) {
        (void)HAL_I2CEx_ConfigAnalogFilter(hi2c, I2C_ANALOGFILTER_ENABLE);
        (void)HAL_I2CEx_ConfigDigitalFilter(hi2c, 0U);
    }
}

edge_ai::PipelineConfig default_cfg() noexcept {
    edge_ai::PipelineConfig cfg{};
    cfg.sample_period_ms = 1000U;
    cfg.sht45_wait_ms = 10U;
    cfg.sgp41_wait_ms = 50U;
    cfg.i2c_timeout_ms = 50U;
    cfg.conditioning_cycles = 10U;
    cfg.ewma_alpha = 0.05f;
    cfg.ewma_warmup_samples = 20U;
    cfg.fallback_voc_threshold = 450.0f;
    return cfg;
}

telemetry_state_t hal_classify(void *ctx,
                               const env_sample_t &sample,
                               float voc_residual,
                               bool warmed_up) noexcept {
    auto *bridge = static_cast<BridgeContext *>(ctx);
    if (!warmed_up || bridge == nullptr || bridge->pipeline == nullptr) {
        if (bridge != nullptr) {
            bridge->last_ml_cycles = 0U;
            bridge->last_anom_pct = 0U;
        }
        return TELEMETRY_STATE_CALIBRATING;
    }

    const std::uint32_t start_cyc = DWT->CYCCNT;
    const auto feats = edge_ai::tinyml::extract_features(
        bridge->pipeline->ring_buffer(),
        sample,
        voc_residual,
        bridge->pipeline->ewma().baseline());
    const auto res = edge_ai::tinyml::classify(feats);
    const std::uint32_t elapsed = static_cast<std::uint32_t>(DWT->CYCCNT - start_cyc);

    bridge->last_ml_cycles = elapsed;
    if (elapsed > bridge->max_ml_cycles) {
        bridge->max_ml_cycles = elapsed;
    }
    const float pct_f = (res.anomaly_probability * 100.0f) + 0.5f;
    bridge->last_anom_pct =
        (pct_f >= 100.0f) ? 100U : ((pct_f <= 0.0f) ? 0U : static_cast<std::uint8_t>(pct_f));
    return res.state;
}

edge_ai::PlatformOps default_ops() noexcept {
    edge_ai::PlatformOps ops{};
    ops.ctx = &g_bridge;
    ops.i2c_write_dma = hal_i2c_write_dma;
    ops.i2c_read_dma = hal_i2c_read_dma;
    ops.uart_send_frame = hal_uart_send_frame;
    ops.classify_fn = hal_classify;
    return ops;
}

PipelineType g_pipeline(default_ops(), default_cfg());

std::uint32_t cycles_to_us(std::uint32_t cycles) noexcept {
    return (cycles + (g_bridge.cycles_per_us / 2U)) / g_bridge.cycles_per_us;
}

#if EDGE_AI_DATA_COLLECTION_MODE
std::int16_t clamp_temp_x100(float temp_c) noexcept {
    if (!std::isfinite(temp_c)) {
        return 0;
    }
    const float scaled = (temp_c >= 0.0f) ? ((temp_c * 100.0f) + 0.5f) : ((temp_c * 100.0f) - 0.5f);
    if (scaled >= 32767.0f) {
        return 32767;
    }
    if (scaled <= -32768.0f) {
        return -32768;
    }
    return static_cast<std::int16_t>(scaled);
}

std::uint16_t clamp_u16(float value) noexcept {
    if (!std::isfinite(value) || value <= 0.0f) {
        return 0U;
    }
    const float rounded = value + 0.5f;
    if (rounded >= 65535.0f) {
        return 65535U;
    }
    return static_cast<std::uint16_t>(rounded);
}

void emit_raw_calibration_frame(std::uint8_t seq,
                                telemetry_state_t state,
                                const env_sample_t &sample,
                                float ewma_base,
                                std::uint8_t prob_pct) noexcept {
    if (g_bridge.huart_esp == nullptr) {
        return;
    }
    telemetry_raw_sample_t raw{};
    raw.seq_id = seq;
    raw.state = state;
    raw.temp_c_x100 = clamp_temp_x100(sample.temp_c);
    raw.rh_pct_x100 = clamp_u16(sample.rel_humidity_pct * 100.0f);
    raw.voc_raw = sample.sgp41_voc_raw;
    raw.nox_raw = sample.sgp41_nox_raw;
    raw.ewma_baseline = clamp_u16(ewma_base);
    raw.prob_pct = prob_pct;
    raw.flags = static_cast<std::uint8_t>(
        (g_pipeline.ewma().is_warmed_up() ? TELEMETRY_RAW_FLAG_WARMED_UP : 0U) |
        (TINYML_USE_INT8 ? TELEMETRY_RAW_FLAG_INT8_MODE : 0U));
    std::uint8_t raw_frame[TELEMETRY_RAW_FRAME_SIZE_BYTES]{};
    telemetry_pack_raw_frame(&raw, raw_frame);
    HAL_UART_Transmit(g_bridge.huart_esp, raw_frame, TELEMETRY_RAW_FRAME_SIZE_BYTES, 20U);
}
#endif

void print_emitted_cycle(const edge_ai::PipelineConfig &cfg) noexcept {
    char line[224];
    const std::uint8_t seq = g_bridge.last_frame[1];
    const auto state = static_cast<telemetry_state_t>(g_bridge.last_frame[2]);
    const std::uint32_t tot_us = cycles_to_us(g_bridge.last_rx_cycles);
    const std::uint32_t ml_us = cycles_to_us(g_bridge.last_ml_cycles);
    const std::uint32_t max_us = cycles_to_us(g_bridge.max_ml_cycles);
#if TINYML_USE_INT8
    const char *ml_mode = "I8";
#else
    const char *ml_mode = "F32";
#endif

    if (state == TELEMETRY_STATE_SENSOR_FAULT) {
        const unsigned long i2c_err =
            (g_bridge.hi2c != nullptr) ? static_cast<unsigned long>(HAL_I2C_GetError(g_bridge.hi2c)) : 0UL;
        std::snprintf(line, sizeof(line),
                      "[SEQ=%03u][FAULT] UART4=[%02X %02X %02X %02X] faults=%lu I2C_err=0x%02lX\r\n",
                      static_cast<unsigned>(seq),
                      static_cast<unsigned>(g_bridge.last_frame[0]),
                      static_cast<unsigned>(g_bridge.last_frame[1]),
                      static_cast<unsigned>(g_bridge.last_frame[2]),
                      static_cast<unsigned>(g_bridge.last_frame[3]),
                      static_cast<unsigned long>(g_pipeline.fault_count()),
                      i2c_err);
        dbg_print(line);
        if (g_bridge.hi2c != nullptr &&
            (HAL_I2C_GetState(g_bridge.hi2c) != HAL_I2C_STATE_READY ||
             HAL_I2C_GetError(g_bridge.hi2c) != HAL_I2C_ERROR_NONE)) {
            recover_i2c_bus(g_bridge.hi2c);
            dbg_print("  [I2C1] Bus/DMA auto-recovery complete\r\n");
        }
        return;
    }

    env_sample_t latest{};
    const auto &rb = g_pipeline.ring_buffer();
    if (rb.empty() || !rb.at(rb.size() - 1U, latest)) {
        return;
    }

    const FixedX100 t = to_fixed_x100(latest.temp_c);
    const FixedX100 rh = to_fixed_x100(latest.rel_humidity_pct);
    const float base_f = g_pipeline.ewma().baseline();
#if EDGE_AI_DATA_COLLECTION_MODE
    emit_raw_calibration_frame(seq, state, latest, base_f, g_bridge.last_anom_pct);
#endif
    const FixedX100 base = to_fixed_x100(base_f);
    const FixedX100 res = to_fixed_x100(static_cast<float>(latest.sgp41_voc_raw) - base_f);
    const std::uint32_t cond_done = g_pipeline.conditioning_done();
    const char *lbl = state_label(state, cond_done, cfg.conditioning_cycles);

    std::snprintf(line, sizeof(line),
                  "[SEQ=%03u][%s %lu/%lu] T=%s%lu.%02luC RH=%lu.%02lu%% VOC=%u NOx=%u | "
                  "EWMA=%lu.%02lu res=%s%lu.%02lu | ML=%s p=%02u%% ml=%luus(max=%luus) | "
                  "UART4=[%02X %02X %02X %02X] | tot=%luus\r\n",
                  static_cast<unsigned>(seq),
                  lbl,
                  static_cast<unsigned long>((cond_done < cfg.conditioning_cycles)
                                                 ? cond_done
                                                 : g_pipeline.ewma().sample_count()),
                  static_cast<unsigned long>((cond_done < cfg.conditioning_cycles)
                                                 ? cfg.conditioning_cycles
                                                 : cfg.ewma_warmup_samples),
                  t.sign, t.whole, t.frac,
                  rh.whole, rh.frac,
                  static_cast<unsigned>(latest.sgp41_voc_raw),
                  static_cast<unsigned>(latest.sgp41_nox_raw),
                  base.whole, base.frac,
                  res.sign, res.whole, res.frac,
                  ml_mode,
                  static_cast<unsigned>(g_bridge.last_anom_pct),
                  static_cast<unsigned long>(ml_us),
                  static_cast<unsigned long>(max_us),
                  static_cast<unsigned>(g_bridge.last_frame[0]),
                  static_cast<unsigned>(g_bridge.last_frame[1]),
                  static_cast<unsigned>(g_bridge.last_frame[2]),
                  static_cast<unsigned>(g_bridge.last_frame[3]),
                  static_cast<unsigned long>(tot_us));
    dbg_print(line);
}

}  // namespace

extern "C" {

void pipeline_init(I2C_HandleTypeDef *hi2c,
                   UART_HandleTypeDef *huart_esp,
                   UART_HandleTypeDef *huart_dbg) {
    g_bridge.hi2c = hi2c;
    g_bridge.huart_esp = huart_esp;
    g_bridge.huart_dbg = huart_dbg;
    g_bridge.pipeline = &g_pipeline;
    g_bridge.frame_emitted = false;
    g_bridge.last_rx_cycles = 0U;
    g_bridge.last_ml_cycles = 0U;
    g_bridge.max_ml_cycles = 0U;
    g_bridge.last_anom_pct = 0U;

    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_irq_tx_done = 0U;
    g_irq_rx_done = 0U;
    g_irq_err = 0U;
    __set_PRIMASK(primask);

    enable_dwt_cycle_counter();
    const std::uint32_t now_ms = HAL_GetTick();
    g_pipeline.reset(now_ms);
    dbg_print("SensorPipeline DMA FSM ready (10s SGP41 cond -> EWMA + TinyML INT8 @ 1Hz)\r\n");
    g_pipeline.trigger_sample(now_ms);
}

void pipeline_tick(void) {
    std::uint8_t tx_done = 0U;
    std::uint32_t tx_ms = 0U;
    std::uint8_t rx_done = 0U;
    std::uint32_t rx_ms = 0U;
    std::uint8_t err = 0U;
    std::uint32_t err_ms = 0U;

    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (g_irq_err != 0U) {
        err = 1U;
        err_ms = g_irq_err_ms;
        g_irq_err = 0U;
    }
    if (g_irq_tx_done != 0U) {
        tx_done = 1U;
        tx_ms = g_irq_tx_ms;
        g_irq_tx_done = 0U;
    }
    if (g_irq_rx_done != 0U) {
        rx_done = 1U;
        rx_ms = g_irq_rx_ms;
        g_irq_rx_done = 0U;
    }
    __set_PRIMASK(primask);

    if (err != 0U) {
        g_pipeline.on_i2c_error(err_ms);
    }
    if (tx_done != 0U) {
        g_pipeline.on_i2c_tx_done(tx_ms);
    }
    if (rx_done != 0U) {
        const std::uint32_t start_cyc = DWT->CYCCNT;
        g_pipeline.on_i2c_rx_done(rx_ms);
        g_bridge.last_rx_cycles = static_cast<std::uint32_t>(DWT->CYCCNT - start_cyc);
    }

    g_pipeline.on_tick(HAL_GetTick());

    if (g_bridge.frame_emitted) {
        g_bridge.frame_emitted = false;
        print_emitted_cycle(default_cfg());
    }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c == g_bridge.hi2c) {
        g_irq_tx_ms = HAL_GetTick();
        g_irq_tx_done = 1U;
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c == g_bridge.hi2c) {
        g_irq_rx_ms = HAL_GetTick();
        g_irq_rx_done = 1U;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c == g_bridge.hi2c) {
        g_irq_err_ms = HAL_GetTick();
        g_irq_err = 1U;
    }
}

}  // extern "C"
