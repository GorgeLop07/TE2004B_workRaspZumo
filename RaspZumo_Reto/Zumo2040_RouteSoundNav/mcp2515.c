#include "mcp2515.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"

static inline void cs_select(void)   { gpio_put(MCP2515_PIN_CS, 0); }
static inline void cs_deselect(void) { gpio_put(MCP2515_PIN_CS, 1); }

void mcp2515_init(void)
{
    /* Keep the Zumo RGB LED clock inactive. */
    gpio_init(6);
    gpio_put(6, 0);
    gpio_set_dir(6, GPIO_OUT);
    /* Establish CS high before starting SPI. */
    gpio_init(MCP2515_PIN_CS);
    gpio_put(MCP2515_PIN_CS, 1);
    gpio_set_dir(MCP2515_PIN_CS, GPIO_OUT);

    spi_init(MCP2515_SPI_PORT, MCP2515_SPI_BAUD);
    spi_set_format(MCP2515_SPI_PORT, 8,
                   SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(MCP2515_PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(MCP2515_PIN_MOSI, GPIO_FUNC_SPI);
    gpio_init(MCP2515_PIN_INT);
    gpio_set_dir(MCP2515_PIN_INT, GPIO_IN);
    gpio_pull_up(MCP2515_PIN_INT);
    mcp2515_reset();
}

void mcp2515_reset(void) {
    uint8_t cmd = MCP2515_CMD_RESET;
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();
    sleep_ms(10);
}

uint8_t mcp2515_read_register(uint8_t address) {
    uint8_t tx[3] = { MCP2515_CMD_READ, address, 0x00 };
    uint8_t rx[3];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 3);
    cs_deselect();
    return rx[2];
}

void mcp2515_write_register(uint8_t address, uint8_t value) {
    uint8_t tx[3] = { MCP2515_CMD_WRITE, address, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 3);
    cs_deselect();
}

void mcp2515_modify_register(uint8_t address, uint8_t mask, uint8_t value) {
    uint8_t tx[4] = { MCP2515_CMD_BIT_MODIFY, address, mask, value };
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, tx, 4);
    cs_deselect();
}

uint8_t mcp2515_read_status(void) {
    uint8_t tx[2] = { MCP2515_CMD_READ_STATUS, 0x00 };
    uint8_t rx[2];
    cs_select();
    spi_write_read_blocking(MCP2515_SPI_PORT, tx, rx, 2);
    cs_deselect();
    return rx[1];
}

bool mcp2515_set_mode(uint8_t mode)
{
    mcp2515_modify_register(MCP2515_CANCTRL,
                            MCP2515_MODE_MASK, mode);

    absolute_time_t deadline = make_timeout_time_ms(100);
    do {
        uint8_t status = mcp2515_read_register(MCP2515_CANSTAT);
        if ((status & MCP2515_MODE_MASK) == mode) {
            return true;
        }
        sleep_ms(1);
    } while (!time_reached(deadline));
    return false;
}
bool mcp2515_set_bitrate_500kbps_8mhz(void) {
    if (!mcp2515_set_mode(MCP2515_MODE_CONFIG)) {
    return false;
    }
    /* 8 MHz crystal: TQ = 250 ns, 8 TQ per bit (sync 1 + prop 1 + PS1 3 + PS2 3) = 500 kbps, sample at 62.5 % */
    const uint8_t cnf[3] = { 0x00, 0x90, 0x02 };          /* CNF1, CNF2, CNF3 */
    mcp2515_write_register(MCP2515_CNF1, cnf[0]);
    mcp2515_write_register(MCP2515_CNF2, cnf[1]);
    mcp2515_write_register(MCP2515_CNF3, cnf[2]);
    /* Read the timing back before leaving configuration mode (CAN deck, step 6). */
    if (mcp2515_read_register(MCP2515_CNF1) != cnf[0] || mcp2515_read_register(MCP2515_CNF2) != cnf[1] ||
        mcp2515_read_register(MCP2515_CNF3) != (cnf[2] & 0x07))      /* CNF3 bits 5-3 read as 0 */
        return false;
    mcp2515_write_register(MCP2515_CANINTE, MCP2515_CANINTF_RX0IF);
    mcp2515_write_register(MCP2515_RXB0CTRL, 0x64); // accept all, no filters; BUKT: roll over into RXB1 when RXB0 is full
    mcp2515_write_register(MCP2515_RXB1CTRL, 0x60); // accept all messages, no filters/masks
    return true;
}
bool mcp2515_send_message(const can_frame_t *frame) {
    if (frame->dlc > 8) return false;

    uint8_t sidh = (uint8_t)(frame->id >> 3);
    uint8_t sidl = (uint8_t)((frame->id & 0x07) << 5);
    mcp2515_write_register(MCP2515_TXB0SIDH, sidh);
    mcp2515_write_register(MCP2515_TXB0SIDL, sidl);
    mcp2515_write_register(MCP2515_TXB0DLC, frame->dlc);

    for (uint8_t i = 0; i < frame->dlc; i++) {
        mcp2515_write_register(MCP2515_TXB0D0 + i, frame->data[i]);
    }
    uint8_t cmd = MCP2515_CMD_RTS_TXB0;   // request-to-send TXB0
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    cs_deselect();

    uint32_t timeout = 10;
    while ((mcp2515_read_register(MCP2515_TXB0CTRL) & 0x08) && timeout > 0) {
        sleep_ms(1);
        timeout--;
    }
    mcp2515_modify_register(MCP2515_CANINTF, MCP2515_CANINTF_TX0IF, 0x00);
    if (timeout == 0) {
        /* No ACK on the bus: abort so TXB0 can be reloaded. */
        mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x00);
        return false;
    }
    return true;
}
bool mcp2515_message_available(void) {
    return (mcp2515_read_register(MCP2515_CANINTF) & MCP2515_CANINTF_RX0IF) != 0;
}
/* READ STATUS (1 byte) says which receive buffer is full; READ RX BUFFER then clocks out the whole
 * buffer (SIDH, SIDL, EID8, EID0, DLC, D0..D7) in one transaction and the chip clears the RXnIF flag
 * when CS goes high. Was ~14 three-byte register reads per frame. With rollover off, RXB1 only fills
 * while RXB0 is still full, so RXB0 holds the older frame and is read first. */
bool mcp2515_read_message(can_frame_t *frame) {
    uint8_t status = mcp2515_read_status();
    /* 0xFF usually means MISO is floating/high or the MCP2515 is not selected. */
    if (status == 0xFF) return false;
    uint8_t cmd;
    if (status & 0x01) cmd = MCP2515_CMD_READ_RXB0;          /* bit 0: RX0IF */
    else if (status & 0x02) cmd = MCP2515_CMD_READ_RXB1;     /* bit 1: RX1IF */
    else return false;

    uint8_t buf[13];
    cs_select();
    spi_write_blocking(MCP2515_SPI_PORT, &cmd, 1);
    spi_read_blocking(MCP2515_SPI_PORT, 0x00, buf, sizeof buf);   /* 13 dummy bytes clock the frame out */
    cs_deselect();

    frame->id = ((uint32_t)buf[0] << 3) | (buf[1] >> 5);
    frame->dlc = buf[4] & 0x0F;
    if (frame->dlc > 8) return false;                         /* malformed: already cleared by CS high */
    for (uint8_t i = 0; i < 8; ++i) frame->data[i] = i < frame->dlc ? buf[5 + i] : 0;
    return true;
}

void mcp2515_read_errors(mcp2515_errors_t *e) {
    e->tec = mcp2515_read_register(MCP2515_TEC);
    e->rec = mcp2515_read_register(MCP2515_REC);
    e->eflg = mcp2515_read_register(MCP2515_EFLG);
    if (e->eflg & 0xC0)                                   /* RX1OVR/RX0OVR latch until cleared */
        mcp2515_modify_register(MCP2515_EFLG, 0xC0, 0x00);
}
