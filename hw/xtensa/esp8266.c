/*
 * ESP8266 machine: the processor, the memories, the flash with its cache, and
 * the registers that a program without the SDK of Espressif needs. There is no
 * radio.
 *
 * Derived from the model for QEMU 2.1 in the branch xtensa-esp8266 of
 * https://github.com/OSLL/qemu-xtensa:
 *
 * Copyright (c) 2014, Max Filippov, Open Source and Linux Lab.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Open Source and Linux Lab nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * What is modelled strictly, because start code can get it wrong:
 *  - the flash is in the address space only while the cache is on, was flushed
 *    since the last change of its set-up, has the memory for its size, and may
 *    use the SPI bus;
 *  - the instruction memory that the cache takes is not there for the program;
 *  - flash, ROM and instruction memory only take accesses of whole words
 *    (target/xtensa/core-lx106.c);
 *  - the processor runs at the speed that the PLL registers give;
 *  - the watchdog interrupts and then resets the chip. Neither the ROM nor the
 *    model switches it on; the property "watchdog" of esp8266-soc does, to test
 *    start code that has to switch it off;
 *  - a pin only shows the output of the GPIO block if it has that function.
 *
 * Not modelled: the timers FRC1 and FRC2, the counter of the RTC, interrupts of
 * pins, SPI1, erasing and writing the flash. Their registers hold what was
 * written, and -d unimp shows who uses them.
 *
 * Sources: components/esp8266/include/ of ESP8266_RTOS_SDK, commit 858c7c2, for
 * the registers it names; the code of the boot ROM (Cache_Read_Enable,
 * rom_i2c_writeReg) for the cache and the way to the PLL.
 */

#include "qemu/osdep.h"
#include "qemu/datadir.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "cpu.h"
#include "chardev/char-fe.h"
#include "exec/address-spaces.h"
#include "exec/memory.h"
#include "hw/boards.h"
#include "hw/clock.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sysbus.h"
#include "sysemu/block-backend.h"
#include "sysemu/blockdev.h"
#include "sysemu/reset.h"
#include "sysemu/runstate.h"
#include "sysemu/sysemu.h"
#include "trace.h"

#define TYPE_ESP8266_SOC "esp8266-soc"
OBJECT_DECLARE_SIMPLE_TYPE(Esp8266SocState, ESP8266_SOC)

#define DPORT_BASE      0x3ff00000
#define DPORT_SIZE      (256 * KiB)
#define DRAM_BASE       0x3ffe8000
#define DRAM_SIZE       (96 * KiB)
#define ROM_BASE        0x40000000
#define ROM_SIZE        (64 * KiB)
#define IRAM_BASE       0x40100000
#define IRAM_SIZE       (32 * KiB)
#define CACHE_RAM_BASE  0x40108000      /* two halves of 16 KB */
#define CACHE_RAM_HALF  (16 * KiB)
#define FLASH_BASE      0x40200000
#define FLASH_MAX       (16 * MiB)
#define IO_BASE         0x60000000
#define RTC_RAM_BASE    0x60001000
#define RTC_RAM_SIZE    1024

#define XTAL_HZ         26000000

/* Numbers of the interrupts, ETS_*_INUM */
#define UART_INUM       5
#define WDT_INUM        8

/* Blocks of registers, each 256 bytes, from IO_BASE */
enum {
    IO_UART0 = 0x0,
    IO_SPI1  = 0x1,
    IO_SPI0  = 0x2,
    IO_GPIO  = 0x3,
    IO_TIMER = 0x6,
    IO_RTC   = 0x7,
    IO_MUX   = 0x8,
    IO_WDT   = 0x9,
    IO_I2C   = 0xd,
    IO_UART1 = 0xf,
    IO_BLOCKS
};

/* DPORT */
#define R_CACHE_CTRL            (0x0c / 4)
#define   CACHE_FLUSH           BIT(0)
#define   CACHE_FLUSHED         BIT(1)
#define   CACHE_ENABLE          BIT(8)
#define   CACHE_SEGMENT(v)      extract32(v, 16, 3)     /* of 2 MB */
#define   CACHE_MAP_2M          BIT(24)
#define   CACHE_MAP_1M_HIGH     BIT(25)
#define   CACHE_32K             BIT(26)                 /* else 16 KB */
#define   CACHE_SET_UP          (CACHE_32K | CACHE_MAP_1M_HIGH | \
                                 CACHE_MAP_2M | (7u << 16))
#define R_CPU_CTRL              (0x14 / 4)
#define   CPU_DOUBLE_CLOCK      BIT(0)
#define R_CACHE_RAM             (0x24 / 4)
#define   CACHE_RAM_UPPER       BIT(3)
#define   CACHE_RAM_LOWER       BIT(4)
#define DPORT_WORDS             0x40
#define WDEV_RAND               0x20e44

/* SPI */
#define R_SPI_CMD               (0x00 / 4)
#define   SPI_CMD_READ          BIT(31)
#define   SPI_CMD_WREN          BIT(30)
#define   SPI_CMD_WRDI          BIT(29)
#define   SPI_CMD_RDID          BIT(28)
#define   SPI_CMD_RDSR          BIT(27)
#define   SPI_CMD_WRSR          BIT(26)
#define   SPI_CMD_RES           BIT(20)
#define R_SPI_ADDR              (0x04 / 4)
#define R_SPI_CTRL              (0x08 / 4)
#define   SPI_CTRL_AHB          BIT(17)
#define R_SPI_RD_STATUS         (0x10 / 4)
#define R_SPI_W0                (0x40 / 4)

/* Status of the flash chip */
#define FLASH_WRITE_ENABLED     BIT(1)
#define FLASH_STATUS_MASK       0xfffc

/* Analogue registers; the ROM adds four times the "host" to the address */
#define I2C_BLOCK(v)            extract32(v, 0, 8)
#define I2C_REG(v)              extract32(v, 8, 8)
#define I2C_DATA(v)             extract32(v, 16, 8)
#define I2C_WRITE               BIT(24)
#define PLL_HOST                4
#define PLL_BLOCK               103

/* Watchdog */
#define R_WDT_CTL               (0x00 / 4)
#define   WDT_CTL_ENABLE        BIT(0)
#define R_WDT_OP                (0x04 / 4)
#define R_WDT_OP_ND             (0x08 / 4)
#define R_WDT_INT               (0x10 / 4)
#define R_WDT_RST               (0x14 / 4)
#define   WDT_FEED              0x73

/* GPIO */
#define R_GPIO_OUT              (0x00 / 4)
#define R_GPIO_OUT_W1TS         (0x04 / 4)
#define R_GPIO_OUT_W1TC         (0x08 / 4)
#define R_GPIO_ENABLE           (0x0c / 4)
#define R_GPIO_ENABLE_W1TS      (0x10 / 4)
#define R_GPIO_ENABLE_W1TC      (0x14 / 4)
#define R_GPIO_IN               (0x18 / 4)
#define R_GPIO_PIN0             (0x28 / 4)
#define   GPIO_PIN_INT_TYPE     (7u << 7)
/* Boot mode at the pins: 3 is from flash */
#define GPIO_STRAPS             ((7u << 29) | (3u << 16))
/* Pins that nothing drives: pull-ups, and a pull-down at 15 to boot */
#define GPIO_IDLE               0x7fff

/* RTC */
#define R_RTC_RESET_CAUSE       (0x14 / 4)
#define R_RTC_COUNTER           (0x1c / 4)
enum { CAUSE_POWER_ON = 1, CAUSE_WATCHDOG = 4 };

/* UART */
#define R_UART_FIFO             (0x00 / 4)
#define R_UART_INT_RAW          (0x04 / 4)
#define R_UART_INT_ST           (0x08 / 4)
#define R_UART_INT_ENA          (0x0c / 4)
#define R_UART_INT_CLR          (0x10 / 4)
#define   UART_INT_RX_FULL      BIT(0)
#define   UART_INT_TX_EMPTY     BIT(1)
#define   UART_INT_RX_TIMEOUT   BIT(8)
#define R_UART_CLKDIV           (0x14 / 4)
#define R_UART_STATUS           (0x1c / 4)
#define R_UART_CONF0            (0x20 / 4)
#define   UART_CONF0_RX_RESET   BIT(17)
#define R_UART_CONF1            (0x24 / 4)
#define   UART_CONF1_RX_TIMEOUT BIT(31)
#define R_UART_DATE             (0x78 / 4)
#define R_UART_ID               (0x7c / 4)
#define UART_FIFO               128

#define BLOCK_WORDS             64

typedef struct Esp8266Uart {
    CharBackend chr;
    QEMUTimer *tx_timer;
    int64_t tx_end;             /* when the last character will be sent */
    uint32_t reg[BLOCK_WORDS];
    uint8_t rx[UART_FIFO];
    unsigned first, count;
} Esp8266Uart;

struct Esp8266SocState {
    SysBusDevice parent_obj;

    XtensaCPU *cpu;
    Clock *cpu_clock;
    BlockBackend *flash_blk;

    MemoryRegion rom, dram, iram, rtc_ram;
    MemoryRegion cache_ram, cache_ram_part[2];
    MemoryRegion flash, flash_window;
    MemoryRegion dport_io, io;

    uint32_t dport[DPORT_WORDS];
    uint32_t reg[IO_BLOCKS][BLOCK_WORDS];
    uint8_t pll[256];
    bool pll_written[256];
    uint32_t flash_status;
    bool cache_flushed;         /* since the last change of its set-up */
    uint32_t reset_cause;
    unsigned bus_hz;

    bool watchdog_on;           /* after a reset */
    QEMUTimer *watchdog;
    Esp8266Uart uart[2];
    qemu_irq uart_irq;          /* both UARTs have the same number */
    qemu_irq watchdog_irq;
};

/* Clock of the processor */

/* CCOUNT goes on at the new speed from where it is */
static void esp8266_set_cpu_hz(Esp8266SocState *s, unsigned hz)
{
    CPUXtensaState *env = &s->cpu->env;
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t tick = clock_ticks_to_ns(s->cpu->clock, 1) + 1;
    unsigned i;

    if (clock_get_hz(s->cpu_clock) == hz) {
        return;
    }

    env->sregs[CCOUNT] = env->ccount_base +
        (uint32_t)clock_ns_to_ticks(s->cpu->clock, now - env->time_base);
    env->ccount_base = env->sregs[CCOUNT];
    env->ccount_time = env->time_base = now;

    trace_esp8266_cpu_clock(hz);
    clock_update_hz(s->cpu_clock, hz);

    for (i = 0; i < env->config->nccompare; ++i) {
        QEMUTimer *timer = env->ccompare[i].timer;
        uint64_t left =
            (uint64_t)(env->sregs[CCOMPARE + i] - env->sregs[CCOUNT] - 1) + 1;

        if (!timer_pending(timer)) {
            continue;
        }
        /* A match that is due but not yet delivered must not get lost */
        if (timer_expire_time_ns(timer) <= now + tick) {
            timer_mod(timer, now);
        } else {
            timer_mod(timer, now + clock_ticks_to_ns(s->cpu->clock, left));
        }
    }
}

/*
 * How the values of the PLL make the frequency is not documented. Known is
 * that the usual crystal of 26 MHz gives 52 MHz after a reset, and the pair of
 * values that makes 80 MHz of it. The values after a reset are not known; the
 * model has 0.
 */
static void esp8266_update_clock(Esp8266SocState *s)
{
    unsigned hz = 2 * XTAL_HZ;

    if (s->pll[1] == 0x88 && s->pll[2] == 0x91) {
        hz = 80000000;
    } else if (s->pll[1] && s->pll[2]) {
        qemu_log_mask(LOG_UNIMP, "esp8266: PLL registers 1 and 2 = 0x%x, 0x%x: "
                      "frequency unknown, going on with 52 MHz\n",
                      s->pll[1], s->pll[2]);
    }
    s->bus_hz = hz;
    if (s->dport[R_CPU_CTRL] & CPU_DOUBLE_CLOCK) {
        hz *= 2;
    }
    esp8266_set_cpu_hz(s, hz);
}

/* Flash cache */

static void esp8266_update_cache(Esp8266SocState *s)
{
    uint32_t ctrl = s->dport[R_CACHE_CTRL];
    uint32_t ram = s->dport[R_CACHE_RAM];
    bool on = ctrl & CACHE_ENABLE;
    bool bus = s->reg[IO_SPI0][R_SPI_CTRL] & SPI_CTRL_AHB;
    uint32_t need = ctrl & CACHE_32K ? CACHE_RAM_UPPER | CACHE_RAM_LOWER
                                     : CACHE_RAM_UPPER;
    /* The window as spi_flash_cache2phys of the SDK computes it */
    hwaddr offset = CACHE_SEGMENT(ctrl) * 2 * MiB;
    uint64_t size = 1 * MiB;

    if (ctrl & CACHE_MAP_2M) {
        size = 2 * MiB;
    } else if (ctrl & CACHE_MAP_1M_HIGH) {
        offset += 1 * MiB;
    }

    if (on && !s->cache_flushed) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "esp8266: flash cache is on without a flush before\n");
    }
    if (on && (ram & (CACHE_RAM_UPPER | CACHE_RAM_LOWER)) != need) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "esp8266: flash cache of %d KB is on, but its memory is "
                      "0x%x and not 0x%x\n",
                      ctrl & CACHE_32K ? 32 : 16, ram, need);
        on = false;
    }

    memory_region_transaction_begin();
    memory_region_set_alias_offset(&s->flash_window, offset);
    memory_region_set_size(&s->flash_window, size);
    memory_region_set_enabled(&s->flash_window,
                              on && bus && s->cache_flushed);
    memory_region_set_enabled(&s->cache_ram_part[0], !(ram & CACHE_RAM_LOWER));
    memory_region_set_enabled(&s->cache_ram_part[1], !(ram & CACHE_RAM_UPPER));
    memory_region_transaction_commit();
    trace_esp8266_cache(on, bus, s->cache_flushed, offset);
}

/* DPORT */

static uint64_t esp8266_dport_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp8266SocState *s = opaque;
    uint32_t value = 0;

    if (addr / 4 < DPORT_WORDS) {
        value = s->dport[addr / 4];
    } else if (addr == WDEV_RAND) {
        qemu_guest_getrandom_nofail(&value, sizeof(value));
    } else {
        qemu_log_mask(LOG_UNIMP, "esp8266: read of 0x%x\n",
                      (unsigned)(DPORT_BASE + addr));
    }
    trace_esp8266_read(DPORT_BASE + addr, value);
    return value;
}

static void esp8266_dport_write(void *opaque, hwaddr addr, uint64_t value,
                                unsigned size)
{
    Esp8266SocState *s = opaque;
    unsigned n = addr / 4;

    trace_esp8266_write(DPORT_BASE + addr, value);
    if (n >= DPORT_WORDS) {
        qemu_log_mask(LOG_UNIMP, "esp8266: write to 0x%x\n",
                      (unsigned)(DPORT_BASE + addr));
        return;
    }

    switch (n) {
    case R_CACHE_CTRL:
        /* The ROM flushes first, sets up then, and does not flush again */
        value &= ~CACHE_FLUSHED;
        if (value & CACHE_FLUSH) {
            value |= CACHE_FLUSHED;
            s->cache_flushed = true;
        } else if (s->dport[n] & CACHE_ENABLE &&
                   (s->dport[n] ^ value) & CACHE_SET_UP) {
            s->cache_flushed = false;
        }
        s->dport[n] = value;
        esp8266_update_cache(s);
        break;

    case R_CACHE_RAM:
        s->dport[n] = value;
        esp8266_update_cache(s);
        break;

    case R_CPU_CTRL:
        s->dport[n] = value;
        esp8266_update_clock(s);
        break;

    default:
        s->dport[n] = value;
        break;
    }
}

/* UART */

/* Characters that wait in the transmitter; one takes ten bits */
static unsigned esp8266_uart_tx_count(Esp8266SocState *s, Esp8266Uart *u,
                                      int64_t *char_ns)
{
    int64_t left = u->tx_end - qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint32_t divider = MAX(u->reg[R_UART_CLKDIV] & 0xfffff, 1);

    *char_ns = muldiv64(divider * 10ull, NANOSECONDS_PER_SECOND, s->bus_hz);
    return left <= 0 ? 0 : DIV_ROUND_UP(left, *char_ns);
}

static void esp8266_uart_update(Esp8266SocState *s, Esp8266Uart *u)
{
    unsigned rx_full = extract32(u->reg[R_UART_CONF1], 0, 7);
    unsigned tx_empty = extract32(u->reg[R_UART_CONF1], 8, 7);
    int64_t char_ns;
    unsigned waiting = esp8266_uart_tx_count(s, u, &char_ns);
    bool level = false;
    int i;

    /* These two are levels: they come back as long as the reason is there */
    if (u->count && u->count >= rx_full) {
        u->reg[R_UART_INT_RAW] |= UART_INT_RX_FULL;
    }
    if (waiting <= tx_empty) {
        u->reg[R_UART_INT_RAW] |= UART_INT_TX_EMPTY;
        timer_del(u->tx_timer);
    } else {
        timer_mod(u->tx_timer, u->tx_end - tx_empty * char_ns);
    }

    u->reg[R_UART_INT_ST] = u->reg[R_UART_INT_RAW] & u->reg[R_UART_INT_ENA];
    for (i = 0; i < 2; i++) {
        level |= s->uart[i].reg[R_UART_INT_ST] != 0;
    }
    qemu_set_irq(s->uart_irq, level);
}

static void esp8266_uart0_sent(void *opaque)
{
    Esp8266SocState *s = opaque;

    esp8266_uart_update(s, &s->uart[0]);
}

static void esp8266_uart1_sent(void *opaque)
{
    Esp8266SocState *s = opaque;

    esp8266_uart_update(s, &s->uart[1]);
}

static uint32_t esp8266_uart_read(Esp8266SocState *s, Esp8266Uart *u,
                                  unsigned n)
{
    uint32_t value = u->reg[n];
    int64_t char_ns;

    if (n == R_UART_FIFO) {
        value = 0;
        if (u->count) {
            value = u->rx[u->first];
            u->first = (u->first + 1) % UART_FIFO;
            u->count--;
            qemu_chr_fe_accept_input(&u->chr);
        }
    } else if (n == R_UART_STATUS) {
        value = u->count | esp8266_uart_tx_count(s, u, &char_ns) << 16;
    }
    return value;
}

/*
 * The text goes out at once and whatever the divider is, but the FIFO empties
 * as fast as the divider says.
 */
static void esp8266_uart_send(Esp8266SocState *s, Esp8266Uart *u, uint8_t byte)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), char_ns;

    if (esp8266_uart_tx_count(s, u, &char_ns) >= UART_FIFO) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "esp8266: character 0x%x for a UART with a full FIFO\n",
                      byte);
        return;
    }
    u->tx_end = MAX(u->tx_end, now) + char_ns;
    qemu_chr_fe_write_all(&u->chr, &byte, 1);
}

static void esp8266_uart_write(Esp8266SocState *s, Esp8266Uart *u,
                               unsigned n, uint32_t value)
{
    switch (n) {
    case R_UART_FIFO:
        esp8266_uart_send(s, u, value);
        break;
    case R_UART_INT_CLR:
        u->reg[R_UART_INT_RAW] &= ~value;
        break;
    case R_UART_INT_RAW:
    case R_UART_INT_ST:
    case R_UART_STATUS:
        break;
    case R_UART_CONF0:
        u->reg[n] = value;
        if (value & UART_CONF0_RX_RESET) {
            u->count = 0;
            qemu_chr_fe_accept_input(&u->chr);
        }
        break;
    default:
        u->reg[n] = value;
        break;
    }
    esp8266_uart_update(s, u);
}

static int esp8266_uart_can_receive(Esp8266Uart *u)
{
    return UART_FIFO - u->count;
}

static void esp8266_uart_receive(Esp8266SocState *s, Esp8266Uart *u,
                                 const uint8_t *buf, int size)
{
    int i;

    for (i = 0; i < size && u->count < UART_FIFO; i++) {
        u->rx[(u->first + u->count++) % UART_FIFO] = buf[i];
    }
    /* The timeout is over as soon as the characters of one call are in */
    if (u->reg[R_UART_CONF1] & UART_CONF1_RX_TIMEOUT) {
        u->reg[R_UART_INT_RAW] |= UART_INT_RX_TIMEOUT;
    }
    esp8266_uart_update(s, u);
}

static int esp8266_uart0_can_receive(void *opaque)
{
    Esp8266SocState *s = opaque;

    return esp8266_uart_can_receive(&s->uart[0]);
}

static void esp8266_uart0_receive(void *opaque, const uint8_t *buf, int size)
{
    Esp8266SocState *s = opaque;

    esp8266_uart_receive(s, &s->uart[0], buf, size);
}

static void esp8266_uart_reset(Esp8266Uart *u)
{
    memset(u->reg, 0, sizeof(u->reg));
    u->reg[R_UART_CLKDIV] = 0x2b6;
    u->reg[R_UART_CONF0] = 0x1c;
    u->reg[R_UART_CONF1] = 0x6060;
    u->reg[R_UART_DATE] = 0x62000;
    u->reg[R_UART_ID] = 0x500;
    u->first = u->count = 0;
    u->tx_end = 0;
    timer_del(u->tx_timer);
    qemu_chr_fe_accept_input(&u->chr);
}

/* SPI: what the ROM does to read the flash; there is no erase and no write */

static void esp8266_spi0_command(Esp8266SocState *s, uint32_t command)
{
    uint32_t *reg = s->reg[IO_SPI0];

    if (command & SPI_CMD_READ) {
        uint32_t from = extract32(reg[R_SPI_ADDR], 0, 24);
        uint32_t length = MIN(extract32(reg[R_SPI_ADDR], 24, 8), 64);
        uint8_t *flash = memory_region_get_ram_ptr(&s->flash);
        unsigned i, shift;

        for (i = 0; i < length; i++) {
            shift = i % 4 * 8;
            reg[R_SPI_W0 + i / 4] = deposit32(reg[R_SPI_W0 + i / 4], shift, 8,
                                              flash[(from + i) % FLASH_MAX]);
        }
    }
    if (command & SPI_CMD_WREN) {
        s->flash_status |= FLASH_WRITE_ENABLED;
    }
    if (command & SPI_CMD_WRDI) {
        s->flash_status &= ~FLASH_WRITE_ENABLED;
    }
    if (command & SPI_CMD_WRSR && s->flash_status & FLASH_WRITE_ENABLED) {
        s->flash_status = reg[R_SPI_RD_STATUS] & FLASH_STATUS_MASK;
    }
    if (command & SPI_CMD_RDSR) {
        reg[R_SPI_RD_STATUS] = s->flash_status;
    }
    /* RES wakes the flash up, which never sleeps here */
    if (command & ~(SPI_CMD_READ | SPI_CMD_WREN | SPI_CMD_WRDI |
                    SPI_CMD_RDSR | SPI_CMD_WRSR | SPI_CMD_RES)) {
        qemu_log_mask(LOG_UNIMP, "esp8266: SPI command 0x%x\n", command);
    }
}

/* Watchdog */

/* Two stages of 2^n * 0.8 ms: an interrupt after the first, then the reset */
static void esp8266_watchdog_wait(Esp8266SocState *s, unsigned n)
{
    timer_mod(s->watchdog, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (800ull * SCALE_US << extract32(s->reg[IO_WDT][n], 0, 4)));
}

static void esp8266_watchdog_start(Esp8266SocState *s)
{
    s->reg[IO_WDT][R_WDT_INT] = 0;
    qemu_irq_lower(s->watchdog_irq);
    if (s->reg[IO_WDT][R_WDT_CTL] & WDT_CTL_ENABLE) {
        esp8266_watchdog_wait(s, R_WDT_OP);
    } else {
        timer_del(s->watchdog);
    }
}

static void esp8266_watchdog_bites(void *opaque)
{
    Esp8266SocState *s = opaque;

    trace_esp8266_watchdog(s->reg[IO_WDT][R_WDT_INT] ? "reset" : "interrupt");
    if (!s->reg[IO_WDT][R_WDT_INT]) {
        s->reg[IO_WDT][R_WDT_INT] = 1;
        qemu_irq_raise(s->watchdog_irq);
        esp8266_watchdog_wait(s, R_WDT_OP_ND);
    } else {
        s->reset_cause = CAUSE_WATCHDOG;
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
}

/* Pins */

/* Outputs of the GPIO block that reach their pin */
static uint32_t esp8266_gpio_driven(Esp8266SocState *s)
{
    /* The pin of each register of IO_MUX, from the second one on */
    static const uint8_t pin[] = {
        12, 13, 14, 15, 3, 1, 6, 7, 8, 9, 10, 11, 0, 2, 4, 5
    };
    uint32_t driven = 0;
    unsigned i;

    for (i = 0; i < ARRAY_SIZE(pin); i++) {
        uint32_t mux = s->reg[IO_MUX][i + 1];
        unsigned function = extract32(mux, 4, 2) | extract32(mux, 8, 1) << 2;
        bool plain = pin[i] == 0 || pin[i] == 2 || pin[i] == 4 || pin[i] == 5;

        if (function == (plain ? 0 : 3)) {
            driven |= BIT(pin[i]);
        }
    }
    return driven & s->reg[IO_GPIO][R_GPIO_ENABLE];
}

static void esp8266_gpio_write(Esp8266SocState *s, unsigned n, uint32_t value)
{
    uint32_t *reg = s->reg[IO_GPIO];

    switch (n) {
    case R_GPIO_OUT_W1TS:
        reg[R_GPIO_OUT] |= value;
        break;
    case R_GPIO_OUT_W1TC:
        reg[R_GPIO_OUT] &= ~value;
        break;
    case R_GPIO_ENABLE_W1TS:
        reg[R_GPIO_ENABLE] |= value;
        break;
    case R_GPIO_ENABLE_W1TC:
        reg[R_GPIO_ENABLE] &= ~value;
        break;
    case R_GPIO_IN:
        break;
    default:
        reg[n] = value;
        if (n >= R_GPIO_PIN0 && n < R_GPIO_PIN0 + 16 &&
            value & GPIO_PIN_INT_TYPE) {
            qemu_log_mask(LOG_UNIMP, "esp8266: interrupt of GPIO %u\n",
                          n - R_GPIO_PIN0);
        }
        break;
    }
}

/* All registers from IO_BASE */

static uint64_t esp8266_io_read(void *opaque, hwaddr addr, unsigned size)
{
    Esp8266SocState *s = opaque;
    unsigned block = addr / 256, n = addr % 256 / 4;
    uint32_t value = 0, driven;

    switch (block) {
    case IO_UART0:
        value = esp8266_uart_read(s, &s->uart[0], n);
        break;
    case IO_UART1:
        value = esp8266_uart_read(s, &s->uart[1], n);
        break;
    case IO_GPIO:
        value = s->reg[block][n];
        if (n == R_GPIO_IN) {
            driven = esp8266_gpio_driven(s);
            value = GPIO_STRAPS | (GPIO_IDLE & ~driven) |
                    (s->reg[block][R_GPIO_OUT] & driven);
        }
        break;
    case IO_RTC:
        value = s->reg[block][n];
        if (n == R_RTC_COUNTER) {
            qemu_log_mask(LOG_UNIMP, "esp8266: counter of the RTC\n");
        }
        break;
    default:
        if (block < IO_BLOCKS) {
            value = s->reg[block][n];
        }
        if (block >= IO_BLOCKS || block == IO_TIMER || block == IO_SPI1) {
            qemu_log_mask(LOG_UNIMP, "esp8266: read of 0x%x\n",
                          (unsigned)(IO_BASE + addr));
        }
        break;
    }
    /* Two status bits of the radio that the ROM waits for */
    if (addr == 0x57c) {
        value = 0x80000000;
    } else if (addr == 0xd4c) {
        value = 0x01000000;
    }
    trace_esp8266_read(IO_BASE + addr, value);
    return value >> addr % 4 * 8;
}

static void esp8266_io_write(void *opaque, hwaddr addr, uint64_t value,
                             unsigned size)
{
    Esp8266SocState *s = opaque;
    unsigned block = addr / 256, n = addr % 256 / 4;
    uint32_t *reg, before, driven;

    trace_esp8266_write(IO_BASE + addr, value);
    if (block >= IO_BLOCKS || block == IO_TIMER || block == IO_SPI1) {
        qemu_log_mask(LOG_UNIMP, "esp8266: write to 0x%x\n",
                      (unsigned)(IO_BASE + addr));
        if (block >= IO_BLOCKS) {
            return;
        }
    }
    reg = s->reg[block];

    switch (block) {
    case IO_UART0:
    case IO_UART1: {
        Esp8266Uart *u = &s->uart[block == IO_UART1];

        if (size < 4 && n != R_UART_FIFO) {
            value = deposit32(u->reg[n], addr % 4 * 8, size * 8, value);
        }
        /* Bytes 1 to 3 of the FIFO are not there */
        if (n != R_UART_FIFO || addr % 4 == 0) {
            esp8266_uart_write(s, u, n, value);
        }
        break;
    }

    case IO_SPI0:
        if (n == R_SPI_CMD) {
            esp8266_spi0_command(s, value);
        } else {
            reg[n] = value;
            if (n == R_SPI_CTRL) {
                esp8266_update_cache(s);
            }
        }
        break;

    case IO_GPIO:
    case IO_MUX:
        driven = esp8266_gpio_driven(s);
        before = s->reg[IO_GPIO][R_GPIO_OUT] & driven;
        if (block == IO_GPIO) {
            esp8266_gpio_write(s, n, value);
        } else {
            reg[n] = value;
        }
        if (driven != esp8266_gpio_driven(s) ||
            before != (s->reg[IO_GPIO][R_GPIO_OUT] & driven)) {
            driven = esp8266_gpio_driven(s);
            trace_esp8266_gpio(s->reg[IO_GPIO][R_GPIO_OUT] & driven, driven);
        }
        break;

    case IO_WDT:
        if (n == R_WDT_INT) {
            break;
        }
        reg[n] = value;
        if (n == R_WDT_CTL || (n == R_WDT_RST && value == WDT_FEED)) {
            esp8266_watchdog_start(s);
        }
        break;

    case IO_I2C:
        if (n == PLL_HOST && I2C_BLOCK(value) == PLL_BLOCK) {
            if (value & I2C_WRITE) {
                s->pll[I2C_REG(value)] = I2C_DATA(value);
                s->pll_written[I2C_REG(value)] = true;
                esp8266_update_clock(s);
            } else {
                if (!s->pll_written[I2C_REG(value)]) {
                    qemu_log_mask(LOG_UNIMP, "esp8266: PLL register %u after a "
                                  "reset is not known\n",
                                  (unsigned)I2C_REG(value));
                }
                value = deposit32(value, 16, 8, s->pll[I2C_REG(value)]);
            }
        }
        reg[n] = value;         /* bit 25, busy, is never set */
        break;

    default:
        reg[n] = value;
        break;
    }
}

/*
 * The drivers of Espressif read and write the FIFO of a UART by bytes. For the
 * other registers they only use whole words.
 */
static bool esp8266_io_accepts(void *opaque, hwaddr addr, unsigned size,
                               bool is_write, MemTxAttrs attrs)
{
    return size == 4 || addr / 256 == IO_UART0 || addr / 256 == IO_UART1;
}

static const MemoryRegionOps esp8266_dport_ops = {
    .read = esp8266_dport_read,
    .write = esp8266_dport_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps esp8266_io_ops = {
    .read = esp8266_io_read,
    .write = esp8266_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
        .accepts = esp8266_io_accepts,
    },
};

static void esp8266_soc_reset(DeviceState *dev)
{
    Esp8266SocState *s = ESP8266_SOC(dev);

    memset(s->dport, 0, sizeof(s->dport));
    memset(s->reg, 0, sizeof(s->reg));
    memset(s->pll, 0, sizeof(s->pll));
    memset(s->pll_written, 0, sizeof(s->pll_written));
    s->dport[0x50 / 4] = 0x01000000;    /* some MAC address */
    s->dport[0x54 / 4] = 0x00000001;
    s->dport[0x58 / 4] = 0x00008000;
    s->reg[IO_RTC][R_RTC_RESET_CAUSE] = s->reset_cause;
    s->reset_cause = CAUSE_POWER_ON;
    s->flash_status = 0;
    s->cache_flushed = false;
    if (s->watchdog_on) {
        s->reg[IO_WDT][R_WDT_CTL] = 0x38 | WDT_CTL_ENABLE;
        s->reg[IO_WDT][R_WDT_OP] = s->reg[IO_WDT][R_WDT_OP_ND] = 7;
    }
    esp8266_watchdog_start(s);
    esp8266_uart_reset(&s->uart[0]);
    esp8266_uart_reset(&s->uart[1]);

    cpu_reset(CPU(s->cpu));
    esp8266_update_clock(s);
    esp8266_update_cache(s);
    esp8266_uart_update(s, &s->uart[0]);
    esp8266_uart_update(s, &s->uart[1]);
}

static void esp8266_soc_realize(DeviceState *dev, Error **errp)
{
    Esp8266SocState *s = ESP8266_SOC(dev);
    MemoryRegion *memory = get_system_memory();
    Object *obj = OBJECT(dev);
    int i;

    s->cpu_clock = clock_new(obj, "cpu-clock");
    clock_set_hz(s->cpu_clock, 2 * XTAL_HZ);
    s->cpu = xtensa_cpu_create_with_clock(XTENSA_CPU_TYPE_NAME("lx106"),
                                          s->cpu_clock);
    /* The ROM and not the memory at 0x50000000 has the reset vector */
    xtensa_select_static_vectors(&s->cpu->env, 1);
    s->uart_irq = xtensa_get_extints(&s->cpu->env)[UART_INUM];
    s->watchdog_irq = xtensa_get_extints(&s->cpu->env)[WDT_INUM];

    if (!memory_region_init_rom(&s->rom, obj, "esp8266.rom", ROM_SIZE, errp) ||
        !memory_region_init_ram(&s->dram, obj, "esp8266.dram", DRAM_SIZE,
                                errp) ||
        !memory_region_init_ram(&s->iram, obj, "esp8266.iram", IRAM_SIZE,
                                errp) ||
        !memory_region_init_ram(&s->cache_ram, obj, "esp8266.cache-ram",
                                2 * CACHE_RAM_HALF, errp) ||
        !memory_region_init_ram(&s->rtc_ram, obj, "esp8266.rtc-ram",
                                RTC_RAM_SIZE, errp) ||
        !memory_region_init_rom(&s->flash, obj, "esp8266.flash", FLASH_MAX,
                                errp)) {
        return;
    }
    memory_region_add_subregion(memory, ROM_BASE, &s->rom);
    memory_region_add_subregion(memory, DRAM_BASE, &s->dram);
    memory_region_add_subregion(memory, IRAM_BASE, &s->iram);
    memory_region_add_subregion(memory, RTC_RAM_BASE, &s->rtc_ram);

    for (i = 0; i < 2; i++) {
        memory_region_init_alias(&s->cache_ram_part[i], obj,
                                 "esp8266.cache-ram-part", &s->cache_ram,
                                 i * CACHE_RAM_HALF, CACHE_RAM_HALF);
        memory_region_add_subregion(memory,
                                    CACHE_RAM_BASE + i * CACHE_RAM_HALF,
                                    &s->cache_ram_part[i]);
    }

    memset(memory_region_get_ram_ptr(&s->flash), 0xff, FLASH_MAX);
    if (s->flash_blk) {
        int64_t size = blk_getlength(s->flash_blk);

        if (size < 0 || size > FLASH_MAX) {
            error_setg(errp, "the flash image has to have at most 16 MB");
            return;
        }
        if (blk_pread(s->flash_blk, 0, size,
                      memory_region_get_ram_ptr(&s->flash), 0) < 0) {
            error_setg(errp, "could not read the flash image");
            return;
        }
    }
    memory_region_init_alias(&s->flash_window, obj, "esp8266.flash-window",
                             &s->flash, 0, 1 * MiB);
    memory_region_set_enabled(&s->flash_window, false);
    memory_region_add_subregion(memory, FLASH_BASE, &s->flash_window);

    memory_region_init_io(&s->dport_io, obj, &esp8266_dport_ops, s,
                          "esp8266.dport", DPORT_SIZE);
    memory_region_add_subregion(memory, DPORT_BASE, &s->dport_io);
    memory_region_init_io(&s->io, obj, &esp8266_io_ops, s, "esp8266.io",
                          4 * KiB);
    memory_region_add_subregion(memory, IO_BASE, &s->io);

    s->watchdog = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp8266_watchdog_bites, s);
    s->uart[0].tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp8266_uart0_sent,
                                       s);
    s->uart[1].tx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, esp8266_uart1_sent,
                                       s);
    s->bus_hz = 2 * XTAL_HZ;
    s->reset_cause = CAUSE_POWER_ON;

    qemu_chr_fe_set_handlers(&s->uart[0].chr, esp8266_uart0_can_receive,
                             esp8266_uart0_receive, NULL, NULL, s, NULL, true);
}

static Property esp8266_soc_properties[] = {
    DEFINE_PROP_DRIVE("flash", Esp8266SocState, flash_blk),
    DEFINE_PROP_CHR("serial0", Esp8266SocState, uart[0].chr),
    DEFINE_PROP_CHR("serial1", Esp8266SocState, uart[1].chr),
    DEFINE_PROP_BOOL("watchdog", Esp8266SocState, watchdog_on, false),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp8266_soc_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = esp8266_soc_realize;
    device_class_set_legacy_reset(dc, esp8266_soc_reset);
    device_class_set_props(dc, esp8266_soc_properties);
    /* Reason: maps itself and creates the processor */
    dc->user_creatable = false;
}

static const TypeInfo esp8266_soc_info = {
    .name = TYPE_ESP8266_SOC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Esp8266SocState),
    .class_init = esp8266_soc_class_init,
};

static void esp8266_soc_register(void)
{
    type_register_static(&esp8266_soc_info);
}

type_init(esp8266_soc_register)

static void esp8266_machine_init(MachineState *machine)
{
    DeviceState *soc = qdev_new(TYPE_ESP8266_SOC);
    DriveInfo *flash = drive_get(IF_MTD, 0, 0);
    const char *name = machine->firmware ?: "esp8266.rom";
    char *rom;

    if (flash) {
        qdev_prop_set_drive_err(soc, "flash", blk_by_legacy_dinfo(flash),
                                &error_fatal);
    }
    qdev_prop_set_chr(soc, "serial0", serial_hd(0));
    qdev_prop_set_chr(soc, "serial1", serial_hd(1));
    sysbus_realize_and_unref(SYS_BUS_DEVICE(soc), &error_fatal);

    /* Not a part of QEMU: the ROM belongs to Espressif */
    rom = qemu_find_file(QEMU_FILE_TYPE_BIOS, name);
    if (!rom || load_image_targphys(rom, ROM_BASE, ROM_SIZE) != ROM_SIZE) {
        error_report("no boot ROM of the ESP8266 (64 KB) in the file '%s'; "
                     "name it with -bios", name);
        exit(EXIT_FAILURE);
    }
    g_free(rom);
}

static void esp8266_machine_class_init(MachineClass *mc)
{
    mc->desc = "Espressif ESP8266, without radio";
    mc->init = esp8266_machine_init;
    mc->max_cpus = 1;
    mc->default_ram_size = 0;
}

DEFINE_MACHINE("esp8266", esp8266_machine_class_init)
