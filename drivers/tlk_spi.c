#include "core/include/tlk_spi.h"
#include "common/include/tlk_utils.h"
#include "core/include/tlk_clock.h"
#include "core/include/tlk_gpio.h"
#include "core/include/tlk_plic.h"
#include "properties/tlk_plic.h"
#include "registers/tlk_clock.h"
#include "registers/tlk_spi.h"
#include "system/osal/tlk_osal_priv.h"

#define TLK_SPI_TIMEOUT_US 1000

#define TLK_DECLARE_SPI_MODULE(num) TLK_SPI##num,

enum tlk_spi_module
{
    TLK_FOR_CALL(UNISDK_SPI_COUNT, TLK_DECLARE_SPI_MODULE)
};

enum tlk_spi_irq_status
{
    TLK_SPI_IRQ_RXFIFO_OR = TLK_BIT(0),
    TLK_SPI_IRQ_TXFIFO_UR = TLK_BIT(1),
    TLK_SPI_IRQ_RXFIFO    = TLK_BIT(2),
    TLK_SPI_IRQ_TXFIFO    = TLK_BIT(3),
    TLK_SPI_IRQ_END       = TLK_BIT(4),
    TLK_SPI_IRQ_CMD       = TLK_BIT(5),
};

struct tlk_spi_device
{
    const enum tlk_spi_module     module;
    const uint32_t                irq_num;
    tlk_spi_slave_event_handler_t handler;
    // Not taken by tlk_spi_slave_read/write, which run from the slave event handler (IRQ context)
    TLK_OSAL_PRIV_MUTEX_DEFINE(mutex);
};

struct tlk_spi_device tlk_spi0 = {.module = TLK_SPI0, .irq_num = UNISDK_PLIC_IRQ_NUM_LSPI};

struct tlk_spi_device tlk_spi1 = {.module = TLK_SPI1, .irq_num = UNISDK_PLIC_IRQ_NUM_GSPI};

/* --- config dependencies --- */
static void tlk_lspi_set_pin_mux(struct tlk_gpio_port_pin port_pin)
{
    if (port_pin.pin == TLK_GPIO_PIN_NONE)
    {
        return;
    }

    const struct tlk_gpio_port_pin lspi_cs_def = {TLK_GPIO_PORT_E, TLK_GPIO_PIN_0};

    if (port_pin.port == lspi_cs_def.port && port_pin.pin == lspi_cs_def.pin)
    {
        tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_PULL_UP);
    }
    else
    {
        tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_NO_PULL);
    }

    tlk_gpio_disable(port_pin.port, port_pin.pin);
}

static void tlk_gspi_set_pin_mux(struct tlk_gpio_port_pin port_pin, enum tlk_gpio_mux function)
{
    if (port_pin.pin == TLK_GPIO_PIN_NONE)
    {
        return;
    }

    if (function == TLK_GPIO_MUX_GSPI_CS)
    {
        tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_PULL_UP);
    }
    else
    {
        tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_NO_PULL);
    }

    tlk_gpio_disable(port_pin.port, port_pin.pin);
    tlk_gpio_set_mux(port_pin.port, port_pin.pin, function);
}

static void tlk_spi_rx_set_irq_trig_cnt(enum tlk_spi_module module, uint8_t cnt)
{
    tlk_spi_reg(module).rxfifo_thres = cnt;
}

static void tlk_spi_tx_set_irq_trig_cnt(enum tlk_spi_module module, uint8_t cnt)
{
    tlk_spi_reg(module).txfifo_thres = cnt;
}

static void tlk_spi_slave_set_irq_trigs(enum tlk_spi_module module)
{
    tlk_spi_rx_set_irq_trig_cnt(module, 4);
    tlk_spi_tx_set_irq_trig_cnt(module, 4);
}

static void tlk_spi_set_transmode(enum tlk_spi_module               module,
                                  enum tlk_spi_control2_transmode_e mode)
{
    tlk_spi_reg(module).control2_bit.transmode = mode;
}

static void tlk_spi_set_io_mode(enum tlk_spi_module                       module,
                                enum tlk_spi_control1_data_lane_io_mode_e mode, bool is_3line)
{
    tlk_spi_reg(module).control3_bit.spi_3line = is_3line;
    tlk_spi_reg(module).control1_bit.data_lane_io_mode =
        is_3line ? TLK_SPI_CONTROL1_DATA_LANE_IO_MODE_SINGLE : mode;
}

#define TLK_SPI_GET_ENABLED_IO_MODES_AS_CASE(num)                                                  \
    case TLK_SPI##num:                                                                             \
        enabled_io_modes =                                                                         \
            (TLK_IS_ENABLED(CONFIG_TLK_SPI##num##_SINGLE_MODE) << TLK_SPI_SINGLE_MODE) |           \
            (TLK_IS_ENABLED(CONFIG_TLK_SPI##num##_DUAL_MODE) << TLK_SPI_DUAL_MODE) |               \
            (TLK_IS_ENABLED(CONFIG_TLK_SPI##num##_QUAD_MODE) << TLK_SPI_QUAD_MODE) |               \
            (TLK_IS_ENABLED(CONFIG_TLK_SPI##num##_3LINE_MODE) << TLK_SPI_3_LINE_MODE);             \
        break;

static bool tlk_spi_io_mode_is_enabled(enum tlk_spi_module module, enum tlk_spi_io_mode io_mode)
{
    uint32_t enabled_io_modes = 0;

    switch (module)
    {
        TLK_FOR_CALL(UNISDK_SPI_COUNT, TLK_SPI_GET_ENABLED_IO_MODES_AS_CASE)
    default:
        return false;
    }

    return ((uint32_t) io_mode <= TLK_SPI_3_LINE_MODE) && (enabled_io_modes & TLK_BIT(io_mode));
}

_tlk_attribute_ram_code_sec_ static void tlk_spi_irq_set_mask(enum tlk_spi_module     module,
                                                              enum tlk_spi_irq_status mask)
{
    tlk_spi_reg(module).control0 |= mask;
}

_tlk_attribute_ram_code_sec_ static uint8_t
tlk_spi_irq_get_status(enum tlk_spi_module module, enum tlk_spi_int_status0_e status)
{
    return tlk_spi_reg(module).int_status0 & status;
}

_tlk_attribute_ram_code_sec_ static void tlk_spi_irq_clr_status(enum tlk_spi_module        module,
                                                                enum tlk_spi_int_status0_e status)
{
    tlk_spi_reg(module).int_status0 = status;
}
/* --- config dependencies --- */

/* --- other dependencies --- */
_tlk_attribute_ram_code_sec_ static bool tlk_spi_is_busy(enum tlk_spi_module module)
{
    return tlk_spi_reg(module).status_bit.busy;
}

/* --- other dependencies --- */

/* --- write dependencies --- */
_tlk_attribute_ram_code_sec_ static void tlk_spi_tx_fifo_clr(enum tlk_spi_module module)
{
    tlk_spi_reg(module).status_bit.txfifo_clr_level = 1;
    while (tlk_spi_reg(module).status_bit.txfifo_clr_level)
        ;
}

_tlk_attribute_ram_code_sec_ static bool tlk_spi_tx_fifo_is_num_word(enum tlk_spi_module module)
{
    uint8_t tx_fifo_depth = (module == TLK_SPI0) ? 20 : 8;
    return (tx_fifo_depth - (tlk_spi_reg(module).txfifo_status_bit.txfifo_entries) < 4);
}

_tlk_attribute_ram_code_sec_ static bool tlk_spi_tx_fifo_is_full(enum tlk_spi_module module)
{
    return tlk_spi_reg(module).txfifo_status_bit.txfifo_full;
}

_tlk_attribute_ram_code_sec_ static enum tlk_spi_status
tlk_spi_write(struct tlk_spi_device* dev, const uint8_t* buffer, uint32_t size)
{
    // cacheing instead of extracting at each interration
    const enum tlk_spi_module module         = dev->module;
    volatile uint32_t* const  reg_wr_rd_data = (volatile uint32_t*) tlk_spi_reg(module).wr_rd_data;

    uint32_t word_count = size / 4;
    uint8_t  tail_count = size % 4;

    // When the remaining size in tx_fifo is not less than 4 bytes, the MCU moves the data according
    // to the word length.
    for (uint32_t i = 0; i < word_count; i++)
    {
        if (tlk_spi_tx_fifo_is_num_word(module)) // skip timeout checking for a first time
        {
            TLK_WAIT_FOR_TRUE_OR_TIMEOUT((!tlk_spi_tx_fifo_is_num_word(module)),
                                         (TLK_SPI_TIMEOUT_US),
                                         (return TLK_SPI_TIMEOUT;))
        }
        *reg_wr_rd_data = ((const uint32_t*) buffer)[i];
    }

    // When the remaining size in tx_fifo is less than 4 bytes, the MCU moves the data according to
    // the byte length.
    for (uint8_t i = 0; i < tail_count; i++)
    {
        TLK_WAIT_FOR_TRUE_OR_TIMEOUT(
            (!tlk_spi_tx_fifo_is_full(module)), (TLK_SPI_TIMEOUT_US), (return TLK_SPI_TIMEOUT;))

        tlk_spi_reg(module).wr_rd_data[i] = buffer[(word_count * 4) + i];
    }

    return TLK_SPI_OK;
}

_tlk_attribute_ram_code_sec_ static void tlk_spi_rx_fifo_clr(enum tlk_spi_module module)
{
    tlk_spi_reg(module).status_bit.rxfifo_clr_level = 1;

    while (tlk_spi_reg(module).status_bit.rxfifo_clr_level)
        ;
}

_tlk_attribute_ram_code_sec_ static bool tlk_spi_rx_fifo_is_num_word(enum tlk_spi_module module)
{
    return tlk_spi_reg(module).rxfifo_status_bit.rxfifo_entries < 4;
}

_tlk_attribute_ram_code_sec_ static bool tlk_spi_rx_fifo_is_empty(enum tlk_spi_module module)
{
    return tlk_spi_reg(module).rxfifo_status_bit.rxfifo_empty;
}

_tlk_attribute_ram_code_sec_ static enum tlk_spi_status tlk_spi_read(struct tlk_spi_device* dev,
                                                                     uint8_t* buffer, uint32_t size)
{
    uint32_t word_count = size / 4;
    uint8_t  tail_count = size % 4;

    // When the data size in rx_fifo is not less than 4 bytes, the MCU moves the data according to
    // the word length
    for (uint32_t i = 0; i < word_count; i++)
    {
        TLK_WAIT_FOR_TRUE_OR_TIMEOUT((!tlk_spi_rx_fifo_is_num_word(dev->module)),
                                     (TLK_SPI_TIMEOUT_US),
                                     (return TLK_SPI_TIMEOUT;))

        ((uint32_t*) buffer)[i] = *(volatile uint32_t*) tlk_spi_reg(dev->module).wr_rd_data;
    }

    // When the data size in rx_fifo is less than 4 bytes, the MCU moves the data according to the
    // word length
    for (uint8_t i = 0; i < tail_count; i++)
    {
        TLK_WAIT_FOR_TRUE_OR_TIMEOUT((!tlk_spi_rx_fifo_is_empty(dev->module)),
                                     (TLK_SPI_TIMEOUT_US),
                                     (return TLK_SPI_TIMEOUT;))

        buffer[(word_count * 4) + i] = tlk_spi_reg(dev->module).wr_rd_data[i];
    }

    return TLK_SPI_OK;
}
/* --- read dependencies --- */

/* --- IRQ --- */
_tlk_attribute_ram_code_sec_ static void tlk_spi_irq_handle(struct tlk_spi_device* dev)
{
    if (tlk_spi_irq_get_status(dev->module, TLK_SPI_INT_STATUS0_SLAVE_CMD_INT_STUS))
    {
        tlk_spi_irq_clr_status(dev->module, TLK_SPI_INT_STATUS0_SLAVE_CMD_INT_STUS);

        // Read once: tlk_spi_slave_set_handler may change it at any time
        tlk_spi_slave_event_handler_t handler = dev->handler;

        if (handler != NULL)
        {
            handler(dev, tlk_spi_reg(dev->module).command);
        }
    }
}

_tlk_attribute_ram_code_sec_ static void tlk_lspi_irq_handle(void)
{
    tlk_spi_irq_handle(&tlk_spi0);
}

_tlk_attribute_ram_code_sec_ static void tlk_gspi_irq_handle(void)
{
    tlk_spi_irq_handle(&tlk_spi1);
}

TLK_PLIC_ISR_REGISTER(tlk_lspi_irq_handle, UNISDK_PLIC_IRQ_NUM_LSPI);
TLK_PLIC_ISR_REGISTER(tlk_gspi_irq_handle, UNISDK_PLIC_IRQ_NUM_GSPI);
/* --- IRQ --- */

// Checks that every buffer the transfer type uses is present and not empty: a zero size would wrap
// the count registers (size - 1)
static bool tlk_spi_xfer_is_valid(const struct tlk_spi_xfer* xfer)
{
    bool has_tx = (xfer->tx_buffer != NULL) && xfer->tx_size;
    bool has_rx = (xfer->rx_buffer != NULL) && xfer->rx_size;

    switch (xfer->type)
    {
    case TLK_SPI_NO_DATA:
        return true;

    case TLK_SPI_TX:
    case TLK_SPI_DUMMY_TX:
        return has_tx;

    case TLK_SPI_RX:
    case TLK_SPI_DUMMY_RX:
        return has_rx;

    case TLK_SPI_TRANSCEIVE:
        // tx_size bytes are read back into rx_buffer
        return has_tx && has_rx && (xfer->rx_size >= xfer->tx_size);

    case TLK_SPI_TX_THEN_RX:
    case TLK_SPI_RX_THEN_TX:
    case TLK_SPI_TX_DUMMY_RX:
    case TLK_SPI_RX_DUMMY_TX:
        return has_tx && has_rx;

    default:
        return false;
    }
}

static enum tlk_spi_status tlk_spi_master_xfer_internal(struct tlk_spi_device* dev,
                                                        struct tlk_spi_xfer*   xfer)
{
    enum tlk_spi_status status = TLK_SPI_OK;

    tlk_spi_tx_fifo_clr(dev->module);
    tlk_spi_rx_fifo_clr(dev->module);

    tlk_spi_reg(dev->module).tx_count_bit.count = xfer->tx_size - 1;
    tlk_spi_reg(dev->module).rx_count_bit.count = xfer->rx_size - 1;

    tlk_spi_set_transmode(dev->module, (enum tlk_spi_control2_transmode_e) xfer->type);

    tlk_spi_reg(dev->module).control1_bit.cmd_en = xfer->use_cmd;
    tlk_spi_reg(dev->module).command             = xfer->cmd;

    switch (xfer->type)
    {
    case TLK_SPI_NO_DATA:
        break;
    case TLK_SPI_TRANSCEIVE:
    {
        uint32_t size       = xfer->tx_size;
        uint8_t  chunk_size = 8;

        for (uint32_t i = 0; i < size; i = i + chunk_size)
        {
            if (chunk_size > (size - i))
            {
                chunk_size = size - i;
            }

            status = tlk_spi_write(dev, xfer->tx_buffer + i, chunk_size);

            if (status != TLK_SPI_OK)
            {
                return status;
            }

            if (size < 8)
            {
                // read all if less than chunk
                status = tlk_spi_read(dev, xfer->rx_buffer, chunk_size);
            }
            else if (i == 0)
            {
                // the first read is 1 byte less then chunk
                status = tlk_spi_read(dev, xfer->rx_buffer, chunk_size - 1);
            }
            else if ((size - i) > 8)
            {
                // the middle reads should be with shifted index
                status = tlk_spi_read(dev, xfer->rx_buffer + i - 1, chunk_size);
            }
            else
            {
                // the last read should read 1 byte more
                status = tlk_spi_read(dev, xfer->rx_buffer + i - 1, chunk_size + 1);
            }

            if (status != TLK_SPI_OK)
            {
                return status;
            }

            tlk_spi_rx_fifo_clr(dev->module);
            tlk_spi_tx_fifo_clr(dev->module);
        }

        break;
    }
    case TLK_SPI_TX:
    case TLK_SPI_DUMMY_TX:
    {
        status = tlk_spi_write(dev, xfer->tx_buffer, xfer->tx_size);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        break;
    }
    case TLK_SPI_RX:
    case TLK_SPI_DUMMY_RX:
    {
        status = tlk_spi_read(dev, xfer->rx_buffer, xfer->rx_size);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        break;
    }
    case TLK_SPI_TX_THEN_RX:
    case TLK_SPI_TX_DUMMY_RX:
    {
        status = tlk_spi_write(dev, xfer->tx_buffer, xfer->tx_size);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        status = tlk_spi_read(dev, xfer->rx_buffer, xfer->rx_size);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        break;
    }
    case TLK_SPI_RX_THEN_TX:
    case TLK_SPI_RX_DUMMY_TX:
    {
        status = tlk_spi_read(dev, xfer->rx_buffer, xfer->rx_size - 1);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        status = tlk_spi_write(dev, xfer->tx_buffer, xfer->tx_size);

        if (status != TLK_SPI_OK)
        {
            return status;
        }

        break;
    }
    }

    TLK_WAIT_FOR_TRUE_OR_TIMEOUT(
        (!tlk_spi_is_busy(dev->module)), (TLK_SPI_TIMEOUT_US), (return TLK_SPI_TIMEOUT;))

    return TLK_SPI_OK;
}

/* SPI driver API */

enum tlk_spi_status tlk_spi_pinmux_configure(struct tlk_spi_device* dev, struct tlk_spi_pinmux* mux)
{
    if ((dev == NULL) || (mux == NULL))
    {
        return TLK_SPI_INVALID_ARG;
    }

    TLK_OSAL_PRIV_MUTEX_TAKE(dev->mutex, TLK_OSAL_MAX_DELAY);

    if (dev->module == TLK_SPI0)
    {
        tlk_lspi_set_pin_mux(mux->cs);
        tlk_lspi_set_pin_mux(mux->sck);
        tlk_lspi_set_pin_mux(mux->mosi);
        tlk_lspi_set_pin_mux(mux->miso);
        tlk_lspi_set_pin_mux(mux->io2);
        tlk_lspi_set_pin_mux(mux->io3);
    }

    if (dev->module == TLK_SPI1)
    {
        tlk_gspi_set_pin_mux(mux->cs, TLK_GPIO_MUX_GSPI_CS);
        tlk_gspi_set_pin_mux(mux->sck, TLK_GPIO_MUX_GSPI_SCK);
        tlk_gspi_set_pin_mux(mux->mosi, TLK_GPIO_MUX_GSPI_MOSI);
        tlk_gspi_set_pin_mux(mux->miso, TLK_GPIO_MUX_GSPI_MISO);
        tlk_gspi_set_pin_mux(mux->io2, TLK_GPIO_MUX_GSPI_IO2);
        tlk_gspi_set_pin_mux(mux->io3, TLK_GPIO_MUX_GSPI_IO3);
    }

    TLK_OSAL_PRIV_MUTEX_GIVE(dev->mutex);
    return TLK_SPI_OK;
}

enum tlk_spi_status tlk_spi_master_configure(struct tlk_spi_device* dev, struct tlk_spi_config* cfg)
{
    // The clock divider is computed from the frequency
    if ((dev == NULL) || (cfg == NULL) || !cfg->frequency)
    {
        return TLK_SPI_INVALID_ARG;
    }

    if (!tlk_spi_io_mode_is_enabled(dev->module, cfg->io_mode))
    {
        return TLK_SPI_UNSUPPORTED;
    }

    TLK_OSAL_PRIV_MUTEX_TAKE(dev->mutex, TLK_OSAL_MAX_DELAY);

    // Only the slave uses the IRQ: stops a handler left from an earlier slave configuration
    tlk_plic_interrupt_disable(dev->irq_num);

    // TODO: check if pll is enabled
    if (dev->module == TLK_SPI0)
    {
        // LSPI clock source select pll_clk when div_clock <= 63,
        // select RC 24M when div_clock > 63.
        uint16_t div_clock = tlk_sys_clk->source_clk * 1000000 / cfg->frequency;

        if (div_clock > 63)
        {
            tlk_clock_reg.lspi_clk_set_bit.clkmod = 24 * 1000000 / cfg->frequency;
        }
        else
        {
            tlk_clock_reg.lspi_clk_set_bit.clkmod       = div_clock;
            tlk_clock_reg.lspi_clk_set_bit.clkdiv_hs_rc = 1;
        }

        tlk_clock_reg.lspi_clk_set_bit.clkdiv_reset_release = 1;
    }

    if (dev->module == TLK_SPI1)
    {
        // GSPI clock source select pll_clk when div_clock <= 255,
        // select RC 24M when div_clock > 255.
        uint16_t div_clock = tlk_sys_clk->source_clk * 1000000 / cfg->frequency;

        if (div_clock > 255)
        {
            tlk_clock_reg.gspi_clk_set_bit.clkmod = 24 * 1000000 / cfg->frequency;
        }
        else
        {
            tlk_clock_reg.gspi_clk_set_bit.clkmod       = div_clock;
            tlk_clock_reg.gspi_clk_set_bit.clkdiv_hs_rc = 1;
        }

        tlk_clock_reg.gspi_clk_set_bit.clkdiv_reset_release = 1;
    }

    tlk_spi_reg(dev->module).control3 |=
        TLK_SPI_CONTROL3_SPI_MASTER | TLK_SPI_CONTROL3_DMATX_SOF_CLRTXFIFO_EN |
        TLK_SPI_CONTROL3_DMARX_EOF_CLRRXFIFO_EN | TLK_SPI_CONTROL3_AUTO_HREADY_EN;
    tlk_spi_reg(dev->module).control3_bit.spi_mode = (enum tlk_spi_control3_spi_mode_e) cfg->mode;

    tlk_spi_rx_set_irq_trig_cnt(dev->module, 4);
    tlk_spi_tx_set_irq_trig_cnt(dev->module, 4);

    tlk_spi_set_transmode(dev->module, TLK_SPI_CONTROL2_TRANSMODE_WRITE_ONLY);

    // config
    tlk_spi_set_io_mode(dev->module, cfg->io_mode & 0x03, cfg->io_mode == TLK_SPI_3_LINE_MODE);

    tlk_spi_reg(dev->module).control4_bit.xip_enable = 0;
    tlk_spi_reg(dev->module).control1_bit.cmd_en     = 0;
    tlk_spi_reg(dev->module).control1_bit.addr_en    = 0;

    TLK_OSAL_PRIV_MUTEX_GIVE(dev->mutex);
    return TLK_SPI_OK;
}

enum tlk_spi_status tlk_spi_master_xfer(struct tlk_spi_device* dev, struct tlk_spi_xfer* xfer)
{
    if ((dev == NULL) || (xfer == NULL) || !tlk_spi_xfer_is_valid(xfer))
    {
        return TLK_SPI_INVALID_ARG;
    }

    TLK_OSAL_PRIV_MUTEX_TAKE(dev->mutex, TLK_OSAL_MAX_DELAY);

    enum tlk_spi_status status = tlk_spi_master_xfer_internal(dev, xfer);

    TLK_OSAL_PRIV_MUTEX_GIVE(dev->mutex);
    return status;
}

enum tlk_spi_status tlk_spi_slave_configure(struct tlk_spi_device* dev, struct tlk_spi_config* cfg)
{
    if ((dev == NULL) || (cfg == NULL))
    {
        return TLK_SPI_INVALID_ARG;
    }

    if (!tlk_spi_io_mode_is_enabled(dev->module, cfg->io_mode))
    {
        return TLK_SPI_UNSUPPORTED;
    }

    TLK_OSAL_PRIV_MUTEX_TAKE(dev->mutex, TLK_OSAL_MAX_DELAY);

    // The mutex doesn't stop the IRQ: keep the handler from running on a half-written
    // configuration. Enabled again at the end
    tlk_plic_interrupt_disable(dev->irq_num);

    if (dev->module == TLK_SPI0)
    {
        tlk_clock_reg.lspi_clk_set_bit.clkmod       = tlk_sys_clk->source_clk / tlk_sys_clk->hclk;
        tlk_clock_reg.lspi_clk_set_bit.clkdiv_hs_rc = 1;
        tlk_clock_reg.lspi_clk_set_bit.clkdiv_reset_release = 1;
    }
    else
    {
        tlk_clock_reg.gspi_clk_set_bit.clkmod       = tlk_sys_clk->source_clk / tlk_sys_clk->hclk;
        tlk_clock_reg.gspi_clk_set_bit.clkdiv_hs_rc = 1;
        tlk_clock_reg.gspi_clk_set_bit.clkdiv_reset_release = 1;
    }

    tlk_spi_reg(dev->module).control3_bit.spi_master = 0;
    tlk_spi_reg(dev->module).control3 |= TLK_SPI_CONTROL3_DMATX_SOF_CLRTXFIFO_EN |
                                         TLK_SPI_CONTROL3_DMARX_EOF_CLRRXFIFO_EN |
                                         TLK_SPI_CONTROL3_AUTO_HREADY_EN;
    tlk_spi_reg(dev->module).control3_bit.spi_mode = (enum tlk_spi_control3_spi_mode_e) cfg->mode;

    tlk_spi_slave_set_irq_trigs(dev->module);
    tlk_spi_set_transmode(dev->module, TLK_SPI_CONTROL2_TRANSMODE_WRITE_AND_READ);

    tlk_spi_irq_clr_status(dev->module, (uint8_t) TLK_SPI_IRQ_CMD);
    tlk_spi_irq_set_mask(dev->module, TLK_SPI_IRQ_CMD);

    // config
    tlk_spi_set_io_mode(dev->module, cfg->io_mode & 0x03, cfg->io_mode == TLK_SPI_3_LINE_MODE);

    tlk_spi_reg(dev->module).control4_bit.xip_enable = 0;
    tlk_spi_reg(dev->module).control1_bit.cmd_en     = 1;
    tlk_spi_reg(dev->module).control1_bit.addr_en    = 0;

    tlk_plic_interrupt_enable(dev->irq_num);

    TLK_OSAL_PRIV_MUTEX_GIVE(dev->mutex);
    return TLK_SPI_OK;
}

enum tlk_spi_status tlk_spi_slave_set_handler(struct tlk_spi_device*        dev,
                                              tlk_spi_slave_event_handler_t handler)
{
    // NULL handler is allowed: it disables the events
    if (dev == NULL)
    {
        return TLK_SPI_INVALID_ARG;
    }

    // No lock: a single pointer store, the IRQ handler sees either the old or the new handler
    dev->handler = handler;

    return TLK_SPI_OK;
}

// tlk_spi_slave_write/read take no lock: they are called from the slave event handler (IRQ
// context), where a mutex can't be taken
_tlk_attribute_ram_code_sec_ enum tlk_spi_status tlk_spi_slave_write(struct tlk_spi_device* dev,
                                                                     uint8_t* buffer, uint32_t size)
{
    if ((dev == NULL) || (buffer == NULL))
    {
        return TLK_SPI_INVALID_ARG;
    }

    tlk_spi_tx_fifo_clr(dev->module);
    return tlk_spi_write(dev, buffer, size);
}

_tlk_attribute_ram_code_sec_ enum tlk_spi_status tlk_spi_slave_read(struct tlk_spi_device* dev,
                                                                    uint8_t* buffer, uint32_t size)
{
    if ((dev == NULL) || (buffer == NULL))
    {
        return TLK_SPI_INVALID_ARG;
    }

    tlk_spi_rx_fifo_clr(dev->module);
    return tlk_spi_read(dev, buffer, size);
}

TLK_OSAL_PRIV_INIT(tlk_spi)
{
    TLK_OSAL_PRIV_MUTEX_ASSIGN(tlk_spi0.mutex);
    TLK_OSAL_PRIV_MUTEX_ASSIGN(tlk_spi1.mutex);
}
