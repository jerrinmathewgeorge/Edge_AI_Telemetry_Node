#include "pipeline_bridge.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "sensor_pipeline.h"

namespace {

constexpr std::size_t kRingCapacity = 32U;

struct FixedX100 {
    const char *sign;
    unsigned long whole;
    unsigned long frac;
};

struct BridgeContext {
    I2C_HandleTypeDef *hi2c = nullptr;
    UART_HandleTypeDef *huart_esp = nullptr;
    UART_HandleTypeDef *huart_dbg = nullptr;
    std::uint32_t cycles_per_us = 72U;
    std::uint32_t last_rx_cycles = 0U;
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

edge_ai::PlatformOps default_ops() noexcept {
    edge_ai::PlatformOps ops{};
    ops.ctx = &g_bridge;
    ops.i2c_write_dma = hal_i2c_write_dma;
    ops.i2c_read_dma = hal_i2c_read_dma;
    ops.uart_send_frame = hal_uart_send_frame;
    ops.classify_fn = nullptr;
    return ops;
}

edge_ai::SensorPipeline<kRingCapacity> g_pipeline(default_ops(), default_cfg());

void print_emitted_cycle(const edge_ai::PipelineConfig &cfg) noexcept {
    char line[192];
    const std::uint8_t seq = g_bridge.last_frame[1];
    const auto state = static_cast<telemetry_state_t>(g_bridge.last_frame[2]);
    const std::uint32_t us =
        (g_bridge.last_rx_cycles + (g_bridge.cycles_per_us / 2U)) / g_bridge.cycles_per_us;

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
    const FixedX100 base = to_fixed_x100(base_f);
    const FixedX100 res = to_fixed_x100(static_cast<float>(latest.sgp41_voc_raw) - base_f);
    const std::uint32_t cond_done = g_pipeline.conditioning_done();
    const char *lbl = state_label(state, cond_done, cfg.conditioning_cycles);

    std::snprintf(line, sizeof(line),
                  "[SEQ=%03u][%s %lu/%lu] T=%s%lu.%02luC RH=%lu.%02lu%% VOC=%u NOx=%u | "
                  "EWMA=%lu.%02lu res=%s%lu.%02lu | UART4=[%02X %02X %02X %02X] | %luus\r\n",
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
                  static_cast<unsigned>(g_bridge.last_frame[0]),
                  static_cast<unsigned>(g_bridge.last_frame[1]),
                  static_cast<unsigned>(g_bridge.last_frame[2]),
                  static_cast<unsigned>(g_bridge.last_frame[3]),
                  static_cast<unsigned long>(us));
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
    g_bridge.frame_emitted = false;
    g_bridge.last_rx_cycles = 0U;

    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_irq_tx_done = 0U;
    g_irq_rx_done = 0U;
    g_irq_err = 0U;
    __set_PRIMASK(primask);

    enable_dwt_cycle_counter();
    const std::uint32_t now_ms = HAL_GetTick();
    g_pipeline.reset(now_ms);
    dbg_print("SensorPipeline DMA FSM ready (10s SGP41 conditioning -> EWMA @ 1Hz)\r\n");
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
