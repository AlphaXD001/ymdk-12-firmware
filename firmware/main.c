/* USB keyboard plus Vial raw HID for the YMD012 / APM32F103CBT6 pad.
 * 16 MHz HSE, /2, x9 -> 72 MHz; USB clock 48 MHz.
 * Linked at 0x08004000 so the UF2 bootloader is left in place.
 * Interface 0 is the boot keyboard. Interface 1 is the 32-byte Vial HID.
 * On enumerate it types "hi" once. The keymap lives in RAM.
 */
#include <stdint.h>

#define REG32(a) (*(volatile uint32_t *)(uint32_t)(a))
#define REG16(a) (*(volatile uint16_t *)(uint32_t)(a))

#define RCC_CR       REG32(0x40021000)
#define RCC_CFGR     REG32(0x40021004)
#define RCC_APB2ENR  REG32(0x40021018)
#define RCC_APB1ENR  REG32(0x4002101C)
#define FLASH_ACR    REG32(0x40022000)

#define GPIOA 0x40010800u
#define GPIOB 0x40010C00u
#define GPIOC 0x40011000u

#define USB_BASE  0x40005C00u
#define PMA_BASE  0x40006000u
#define USB_EP(n) REG16(USB_BASE + 4u * (n))
#define USB_CNTR  REG16(USB_BASE + 0x40)
#define USB_ISTR  REG16(USB_BASE + 0x44)
#define USB_DADDR REG16(USB_BASE + 0x4C)
#define USB_BTABLE REG16(USB_BASE + 0x50)

#define CNTR_CTRM   (1u << 15)
#define CNTR_RESETM (1u << 10)
#define CNTR_FRES   (1u << 0)
#define CNTR_PDWN   (1u << 1)
#define NVIC_ICER0  REG32(0xE000E180)
#define NVIC_ICER1  REG32(0xE000E184)
#define NVIC_ICPR0  REG32(0xE000E280)
#define NVIC_ICPR1  REG32(0xE000E284)
#define ISTR_CTR    (1u << 15)
#define ISTR_RESET  (1u << 10)
#define ISTR_DIR    (1u << 4)
#define ISTR_EPID   0x000Fu
#define DADDR_EF    (1u << 7)

#define EP_CTR_RX 0x8000u
#define EP_CTR_TX 0x0080u
#define EP_SETUP  0x0800u
#define EP_TYPE   0x0600u
#define EP_KIND   0x0100u
#define EP_EA     0x000Fu
#define EP_TYPE_CONTROL   0x0200u
#define EP_TYPE_INTERRUPT 0x0600u
#define TX_NAK   0x0020u
#define TX_VALID 0x0030u
#define TX_STALL 0x0010u
#define RX_VALID 0x3000u
#define RX_NAK   0x2000u
#define RX_STALL 0x1000u

#define SYST_CSR REG32(0xE000E010)
#define SYST_RVR REG32(0xE000E014)
#define SYST_CVR REG32(0xE000E018)
#define SCB_VTOR REG32(0xE000ED08)

static volatile uint32_t ms_ticks;

void SysTick_Handler(void) { ms_ticks++; }

/* Busy wait. Used before and during USB connect, so it must not depend on SysTick. */
static void delay_ms(uint32_t ms) {
    while (ms--) {
        for (volatile uint32_t i = 0; i < 12000u; i++) { }
    }
}

static void gpio_enable(uint32_t port) {
    if (port == GPIOA) RCC_APB2ENR |= (1u << 2);
    else if (port == GPIOB) RCC_APB2ENR |= (1u << 3);
    else if (port == GPIOC) RCC_APB2ENR |= (1u << 4);
    RCC_APB2ENR |= (1u << 0); /* AFIO */
}

/* mode: 0 input, 1 out 10 MHz, 2 out 2 MHz, 3 out 50 MHz
 * cnf for output: 0 push-pull. cnf for input: 2 pull */
static void pin_mode(uint32_t port, int pin, int mode, int cnf) {
    volatile uint32_t *cr = (volatile uint32_t *)(port + (pin < 8 ? 0 : 4));
    int shift = (pin & 7) * 4;
    uint32_t v = *cr;
    v &= ~(0xFu << shift);
    v |= ((uint32_t)((cnf << 2) | mode) << shift);
    *cr = v;
}

static void pin_set(uint32_t port, int pin, int high) {
    REG32(port + 0x10) = high ? (1u << pin) : (1u << (pin + 16));
}

static int pin_get(uint32_t port, int pin) {
    return (REG32(port + 0x08) >> pin) & 1;
}

static void pullup(uint32_t port, int pin) {
    pin_mode(port, pin, 0, 2);
    pin_set(port, pin, 1);
}

static void clock_init(void) {
    /* Same 16 MHz plan the stock firmware and the bootloader use. */
    RCC_CR |= 1u;                          /* HSI on */
    while ((RCC_CR & (1u << 1)) == 0) { }
    RCC_CFGR &= ~3u;                       /* SYSCLK = HSI */
    while ((RCC_CFGR & (3u << 2)) != 0) { }
    RCC_CR |= (1u << 16);                  /* HSE on */
    while ((RCC_CR & (1u << 17)) == 0) { }
    RCC_CFGR |= 0x001F0000u;               /* HSE/2, PLL x9 */
    FLASH_ACR = 0x12;                      /* prefetch, 2 wait states */
    RCC_CR |= (1u << 24);                  /* PLL on */
    while ((RCC_CR & (1u << 25)) == 0) { }
    RCC_CFGR = 0x001F6400u;                /* APB1 /2, APB2 /2, PLL src */
    RCC_CFGR |= 2u;                        /* SYSCLK = PLL */
    while ((RCC_CFGR & (3u << 2)) != (2u << 2)) { }
}

/* ---- packet memory (16-bit words on a 32-bit bus) ---- */
static void pma_write(uint16_t offset, const uint8_t *buf, uint16_t len) {
    volatile uint16_t *p = (volatile uint16_t *)(PMA_BASE + (uint32_t)offset * 2u);
    uint16_t n = (len + 1u) >> 1;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t lo = buf[i * 2u];
        uint16_t hi = (i * 2u + 1u < len) ? buf[i * 2u + 1u] : 0;
        *p = (uint16_t)(lo | (hi << 8));
        p += 2;
    }
}

static void pma_u16(uint16_t offset, uint16_t val) {
    *(volatile uint16_t *)(PMA_BASE + (uint32_t)offset * 2u) = val;
}

static uint16_t pma_read_u16(uint16_t offset) {
    return *(volatile uint16_t *)(PMA_BASE + (uint32_t)offset * 2u);
}

static void pma_read(uint16_t offset, uint8_t *buf, uint16_t len) {
    volatile uint16_t *p = (volatile uint16_t *)(PMA_BASE + (uint32_t)offset * 2u);
    for (uint16_t i = 0; i < len; i += 2) {
        uint16_t w = *p;
        p += 2;
        buf[i] = (uint8_t)w;
        if (i + 1u < len) buf[i + 1u] = (uint8_t)(w >> 8);
    }
}

static void ep_set_stat(int ep, uint16_t tx, uint16_t rx, int set_tx, int set_rx) {
    uint16_t cur = (uint16_t)USB_EP(ep);
    uint16_t v = (cur & (EP_TYPE | EP_KIND | EP_EA)) | EP_CTR_RX | EP_CTR_TX;
    if (set_tx) v |= (cur ^ tx) & 0x0030u;
    if (set_rx) v |= (cur ^ rx) & 0x3000u;
    USB_EP(ep) = v;
}

static void ep_set_type_addr(int ep, uint16_t type, uint16_t addr) {
    /* STAT and DTOG are toggle bits: write them as 0 so they do not flip. */
    uint16_t v = type | (addr & EP_EA) | EP_CTR_RX | EP_CTR_TX;
    USB_EP(ep) = v;
}

static void ep_clear_ctr_tx(int ep) {
    uint16_t cur = (uint16_t)USB_EP(ep);
    uint16_t v = (cur & (EP_TYPE | EP_KIND | EP_EA)) | EP_CTR_RX; /* CTR_TX written 0 */
    USB_EP(ep) = v;
}

static void ep_clear_ctr_rx(int ep) {
    uint16_t cur = (uint16_t)USB_EP(ep);
    uint16_t v = (cur & (EP_TYPE | EP_KIND | EP_EA)) | EP_CTR_TX;
    USB_EP(ep) = v;
}

/* BTABLE at 0. EP0 RX 0x40/64, EP0 TX 0x80/64, EP1 TX 0xC0/8, EP2 TX 0xC8/32, EP2 RX 0xE8/32 */
enum { EP0_RX = 0x40, EP0_TX = 0x80, EP1_TX = 0xC0, EP2_TX = 0xC8, EP2_RX = 0xE8 };

static uint8_t address_pending;
static uint8_t configured;
static uint8_t ep1_busy;
static uint8_t ep2_busy;
static uint8_t ep0_expect_out;

static const uint8_t dev_desc[] = {
    18, 1, 0x00, 0x02, 0, 0, 0, 64,
    0x09, 0x12,       /* VID 0x1209 */
    0x12, 0xD0,       /* PID 0xD012 */
    0x00, 0x01, 1, 2, 3, 1
};

static const uint8_t cfg_desc[] = {
    9, 2, 66, 0, 2, 1, 0, 0x80, 50,
    9, 4, 0, 0, 1, 0x03, 1, 1, 0,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0,
    7, 5, 0x81, 3, 8, 0, 10,
    9, 4, 1, 0, 2, 0x03, 0, 0, 0,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 34, 0,
    7, 5, 0x82, 3, 32, 0, 1,
    7, 5, 0x02, 3, 32, 0, 1
};

static const uint8_t hid_report[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0
};

/* Vendor page 0xFF60 usage 0x61, 32-byte in and out, no report id. */
static const uint8_t raw_report[] = {
    0x06, 0x60, 0xFF, 0x09, 0x61, 0xA1, 0x01, 0x09, 0x62, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x75, 0x08, 0x95, 0x20, 0x81, 0x02, 0x09, 0x63, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x75, 0x08, 0x95, 0x20, 0x91, 0x02, 0xC0
};

static const uint8_t str0[] = { 4, 3, 0x09, 0x04 };
static const uint8_t str_mfg[] = { 10, 3, 'M', 0, 'T', 0, 'K', 0, 'B', 0 };
static const uint8_t str_prod[] = { 14, 3, 'Y', 0, 'M', 0, 'D', 0, '0', 0, '1', 0, '2', 0 };
static const uint8_t str_ser[] = { 10, 3, '0', 0, '0', 0, '0', 0, '1', 0 };

_Static_assert(sizeof dev_desc == 18, "device descriptor");
_Static_assert(sizeof cfg_desc == 66, "config descriptor");
_Static_assert(sizeof hid_report == 63, "hid report");
_Static_assert(sizeof raw_report == 34, "raw hid report");

static void ep0_stall(void) {
    ep_set_stat(0, TX_STALL, RX_STALL, 1, 1);
}

static uint8_t ep0_buf[64];
static const uint8_t *ep0_data;
static uint16_t ep0_len;
static uint16_t ep0_sent;

static void ep0_send_chunk(void) {
    uint16_t n = ep0_len - ep0_sent;
    if (n > 64) n = 64;
    pma_write(EP0_TX, ep0_data + ep0_sent, n);
    pma_u16(2, n); /* EP0 TX count */
    ep0_sent += n;
    ep_set_stat(0, TX_VALID, 0, 1, 0);
}

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wlen) {
    if (len > wlen) len = wlen;
    ep0_data = data;
    ep0_len = len;
    ep0_sent = 0;
    ep0_send_chunk();
}

static int hid_send(const uint8_t report[8]) {
    if (!configured || ep1_busy) return 0;
    pma_write(EP1_TX, report, 8);
    pma_u16(10, 8); /* EP1 TX count at BTABLE offset 10 */
    ep1_busy = 1;
    ep_set_stat(1, TX_VALID, 0, 1, 0);
    return 1;
}

/* 4 layers, 3x7 matrix, 3 encoders. Flat big-endian keycodes, encoders after the keys. */
#define MAP_LAYERS 4
#define MAP_ROWS 3
#define MAP_COLS 7
#define MAP_ENCS 3
#define KEYMAP_BYTES (MAP_LAYERS * MAP_ROWS * MAP_COLS * 2)
#define ENC_BYTES (MAP_LAYERS * MAP_ENCS * 2 * 2)
#define MAP_BYTES (KEYMAP_BYTES + ENC_BYTES)

#include "vial_def.inc"

static uint8_t map_bytes[MAP_BYTES];

static void map_put(int off, uint16_t kc) {
    map_bytes[off] = (uint8_t)(kc >> 8);
    map_bytes[off + 1] = (uint8_t)kc;
}

static uint16_t map_at(int off) {
    return (uint16_t)(((uint16_t)map_bytes[off] << 8) | map_bytes[off + 1]);
}

static int key_off(int layer, int row, int col) {
    return ((layer * MAP_ROWS + row) * MAP_COLS + col) * 2;
}

static int enc_off(int layer, int idx, int dir) {
    return KEYMAP_BYTES + ((layer * MAP_ENCS + idx) * 2 + dir) * 2;
}

/* Layer 0 matches the tested letters. Other layers are KC_TRNS. */
static const uint8_t layer0_hid[MAP_ROWS][MAP_COLS] = {
    { 0x14, 0x1A, 0x08, 0x00, 0x17, 0x00, 0x00 }, /* q w e . t . . */
    { 0x04, 0x16, 0x07, 0x00, 0x00, 0x00, 0x00 }, /* a s d */
    { 0x1D, 0x1B, 0x06, 0x19, 0x05, 0x00, 0x00 }, /* z x c v b */
};
static const uint8_t enc_ccw_hid[MAP_ENCS] = { 0x0C, 0x0E, 0x10 }; /* i k m */
static const uint8_t enc_cw_hid[MAP_ENCS] = { 0x12, 0x0F, 0x13 };  /* o l p */

static void keymap_reset(void) {
    for (int i = 0; i < MAP_BYTES; i++) map_bytes[i] = 0;
    for (int layer = 1; layer < MAP_LAYERS; layer++) {
        for (int row = 0; row < MAP_ROWS; row++) {
            for (int col = 0; col < MAP_COLS; col++) map_put(key_off(layer, row, col), 1);
        }
        for (int e = 0; e < MAP_ENCS; e++) {
            map_put(enc_off(layer, e, 0), 1);
            map_put(enc_off(layer, e, 1), 1);
        }
    }
    for (int row = 0; row < MAP_ROWS; row++) {
        for (int col = 0; col < MAP_COLS; col++) map_put(key_off(0, row, col), layer0_hid[row][col]);
    }
    for (int e = 0; e < MAP_ENCS; e++) {
        map_put(enc_off(0, e, 0), enc_ccw_hid[e]);
        map_put(enc_off(0, e, 1), enc_cw_hid[e]);
    }
}

/* Basic keyboard usages only. Media keycodes such as volume need another report. */
static uint8_t hid_of(uint16_t kc) {
    if (kc < 4 || kc > 0xE7) return 0;
    return (uint8_t)kc;
}

static void map_copy_out(uint8_t *dst, int off, int n) {
    for (int i = 0; i < n; i++) dst[i] = (off + i < MAP_BYTES) ? map_bytes[off + i] : 0;
}

static void vial_cmd(uint8_t *msg) {
    switch (msg[1]) {
    case 0x00: {
        static const uint8_t uid[8] = { 0x59, 0x4D, 0x44, 0x30, 0x31, 0x32, 0x00, 0x01 };
        for (int i = 0; i < 32; i++) msg[i] = 0;
        msg[0] = 6; /* Vial protocol 6 */
        for (int i = 0; i < 8; i++) msg[4 + i] = uid[i];
        break;
    }
    case 0x01:
        msg[0] = (uint8_t)vial_def_size;
        msg[1] = (uint8_t)(vial_def_size >> 8);
        msg[2] = (uint8_t)(vial_def_size >> 16);
        msg[3] = (uint8_t)(vial_def_size >> 24);
        break;
    case 0x02: {
        uint32_t start = ((uint32_t)msg[2] | ((uint32_t)msg[3] << 8)) * 32u;
        for (int i = 0; i < 32; i++) msg[i] = 0;
        if (start < vial_def_size) {
            uint32_t n = vial_def_size - start;
            if (n > 32u) n = 32u;
            for (uint32_t i = 0; i < n; i++) msg[i] = vial_def[start + i];
        }
        break;
    }
    case 0x03: {
        int layer = msg[2];
        int idx = msg[3];
        uint16_t ccw = 0;
        uint16_t cw = 0;
        if (layer < MAP_LAYERS && idx < MAP_ENCS) {
            ccw = map_at(enc_off(layer, idx, 0));
            cw = map_at(enc_off(layer, idx, 1));
        }
        msg[0] = (uint8_t)(ccw >> 8);
        msg[1] = (uint8_t)ccw;
        msg[2] = (uint8_t)(cw >> 8);
        msg[3] = (uint8_t)cw;
        break;
    }
    case 0x04: {
        int layer = msg[2];
        int idx = msg[3];
        int dir = msg[4];
        if (layer < MAP_LAYERS && idx < MAP_ENCS && dir < 2)
            map_put(enc_off(layer, idx, dir), (uint16_t)((msg[5] << 8) | msg[6]));
        break;
    }
    case 0x05:
        for (int i = 0; i < 32; i++) msg[i] = 0xFF;
        msg[0] = 1; /* unlocked */
        msg[1] = 0;
        break;
    case 0x07:
        msg[0] = 1;
        msg[1] = 0;
        msg[2] = 0;
        break;
    case 0x09:
        for (int i = 0; i < 32; i++) msg[i] = 0xFF;
        break;
    case 0x0D:
        if (msg[2] == 0) {
            for (int i = 0; i < 32; i++) msg[i] = 0;
        }
        break;
    default:
        break;
    }
}

static void via_cmd(uint8_t *msg) {
    switch (msg[0]) {
    case 0x01:
        msg[1] = 0x00;
        msg[2] = 0x09;
        break;
    case 0x02:
        if (msg[1] == 0x01) {
            uint32_t t = ms_ticks;
            msg[2] = (uint8_t)(t >> 24);
            msg[3] = (uint8_t)(t >> 16);
            msg[4] = (uint8_t)(t >> 8);
            msg[5] = (uint8_t)t;
        } else if (msg[1] == 0x02 || msg[1] == 0x04) {
            msg[2] = msg[3] = msg[4] = msg[5] = 0;
        } else if (msg[1] == 0x03) {
            for (int i = 2; i < 32; i++) msg[i] = 0;
        }
        break;
    case 0x04: {
        uint16_t kc = 0;
        if (msg[1] < MAP_LAYERS && msg[2] < MAP_ROWS && msg[3] < MAP_COLS)
            kc = map_at(key_off(msg[1], msg[2], msg[3]));
        msg[4] = (uint8_t)(kc >> 8);
        msg[5] = (uint8_t)kc;
        break;
    }
    case 0x05:
        if (msg[1] < MAP_LAYERS && msg[2] < MAP_ROWS && msg[3] < MAP_COLS)
            map_put(key_off(msg[1], msg[2], msg[3]), (uint16_t)((msg[4] << 8) | msg[5]));
        break;
    case 0x06:
    case 0x0A:
        keymap_reset();
        break;
    case 0x0C:
        msg[1] = 0;
        break;
    case 0x0D:
        msg[1] = 0;
        msg[2] = 0;
        break;
    case 0x11:
        msg[1] = MAP_LAYERS;
        break;
    case 0x12: {
        int offset = (msg[1] << 8) | msg[2];
        int size = msg[3];
        if (size > 28) size = 28;
        map_copy_out(&msg[4], offset, size);
        break;
    }
    case 0x13: {
        int offset = (msg[1] << 8) | msg[2];
        int size = msg[3];
        if (size > 28) size = 28;
        for (int i = 0; i < size; i++) {
            if (offset + i < MAP_BYTES) map_bytes[offset + i] = msg[4 + i];
        }
        break;
    }
    /* VIA encoder map. msg[3] is 1 for clockwise, 0 for counter-clockwise. */
    case 0x14: {
        uint16_t kc = 0;
        if (msg[1] < MAP_LAYERS && msg[2] < MAP_ENCS && msg[3] < 2)
            kc = map_at(enc_off(msg[1], msg[2], msg[3]));
        msg[4] = (uint8_t)(kc >> 8);
        msg[5] = (uint8_t)kc;
        break;
    }
    case 0x15:
        if (msg[1] < MAP_LAYERS && msg[2] < MAP_ENCS && msg[3] < 2)
            map_put(enc_off(msg[1], msg[2], msg[3]), (uint16_t)((msg[4] << 8) | msg[5]));
        break;
    case 0xFE:
        vial_cmd(msg);
        break;
    case 0x03:
    case 0x0B:
    case 0x0E:
    case 0x0F:
    case 0x10:
        break;
    default:
        msg[0] = 0xFF;
        break;
    }
}

static void raw_send(const uint8_t *buf) {
    pma_write(EP2_TX, buf, 32);
    pma_u16(18, 32);
    ep2_busy = 1;
    ep_set_stat(2, TX_VALID, 0, 1, 0);
}

static void raw_out(void) {
    uint8_t buf[32];
    uint16_t n = pma_read_u16(22) & 0x3FFu;
    if (n > 32) n = 32;
    for (int i = 0; i < 32; i++) buf[i] = 0;
    if (n) pma_read(EP2_RX, buf, n);
    ep_clear_ctr_rx(2);
    ep_set_stat(2, 0, RX_NAK, 0, 1);
    if (n == 32 && !ep2_busy) {
        via_cmd(buf);
        raw_send(buf);
    } else {
        ep_set_stat(2, 0, RX_VALID, 0, 1);
    }
}

static void raw_in_done(void) {
    ep2_busy = 0;
    ep_set_stat(2, TX_NAK, RX_VALID, 1, 1);
}

static void usb_reset(void) {
    configured = 0;
    ep1_busy = 0;
    ep2_busy = 0;
    address_pending = 0;
    ep0_expect_out = 0;
    USB_DADDR = DADDR_EF; /* address 0, enable */
    USB_BTABLE = 0;
    pma_u16(0, EP0_TX);
    pma_u16(2, 0);
    pma_u16(4, EP0_RX);
    pma_u16(6, 0x8400); /* 64-byte RX, BL_SIZE=1 NUM_BLOCK=1 */
    pma_u16(8, EP1_TX);
    pma_u16(10, 0);
    pma_u16(16, EP2_TX);
    pma_u16(18, 0);
    pma_u16(20, EP2_RX);
    pma_u16(22, 0x4000); /* 32-byte RX: NUM_BLOCK 16, BL_SIZE 0 */
    ep_set_type_addr(0, EP_TYPE_CONTROL, 0);
    ep_set_stat(0, TX_NAK, RX_VALID, 1, 1);
    ep_set_type_addr(1, EP_TYPE_INTERRUPT, 1);
    ep_set_stat(1, TX_NAK, 0, 1, 0);
    ep_set_type_addr(2, EP_TYPE_INTERRUPT, 2);
    ep_set_stat(2, TX_NAK, RX_VALID, 1, 1);
}

static void handle_setup(void) {
    uint8_t setup[8];
    uint16_t rxcnt = pma_read_u16(6) & 0x3FFu;
    if (rxcnt > 8) rxcnt = 8;
    pma_read(EP0_RX, setup, 8);
    ep_clear_ctr_rx(0);
    ep_set_stat(0, 0, RX_VALID, 0, 1);
    ep0_expect_out = 0;

    uint8_t bm = setup[0];
    uint8_t req = setup[1];
    uint16_t wvalue = (uint16_t)setup[2] | ((uint16_t)setup[3] << 8);
    uint16_t windex = (uint16_t)setup[4] | ((uint16_t)setup[5] << 8);
    uint16_t wlen = (uint16_t)setup[6] | ((uint16_t)setup[7] << 8);
    (void)rxcnt;

    if ((bm & 0x60) == 0x00) {
        if (req == 6) { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wvalue >> 8);
            uint8_t dindex = (uint8_t)wvalue;
            if (dtype == 1) ep0_send(dev_desc, sizeof dev_desc, wlen);
            else if (dtype == 2) ep0_send(cfg_desc, sizeof cfg_desc, wlen);
            else if (dtype == 3) {
                const uint8_t *s = str0;
                uint16_t n = sizeof str0;
                if (dindex == 1) { s = str_mfg; n = sizeof str_mfg; }
                else if (dindex == 2) { s = str_prod; n = sizeof str_prod; }
                else if (dindex == 3) { s = str_ser; n = sizeof str_ser; }
                ep0_send(s, n, wlen);
            } else if (dtype == 0x22) {
                if (windex == 1) ep0_send(raw_report, sizeof raw_report, wlen);
                else ep0_send(hid_report, sizeof hid_report, wlen);
            }
            else ep0_stall();
        } else if (req == 5) { /* SET_ADDRESS */
            address_pending = (uint8_t)(wvalue & 0x7F);
            ep0_len = 0;
            ep0_sent = 0;
            ep0_data = ep0_buf;
            pma_u16(2, 0);
            ep_set_stat(0, TX_VALID, 0, 1, 0);
        } else if (req == 9) { /* SET_CONFIGURATION */
            configured = (wvalue != 0);
            ep0_len = 0;
            ep0_sent = 0;
            pma_u16(2, 0);
            ep_set_stat(0, TX_VALID, 0, 1, 0);
        } else if (req == 0) { /* GET_STATUS */
            ep0_buf[0] = 0;
            ep0_buf[1] = 0;
            ep0_send(ep0_buf, 2, wlen);
        } else if (req == 8 || req == 10) { /* GET/SET_CONFIGURATION-ish: SET_IDLE via class */
            ep0_stall();
        } else {
            /* SET_FEATURE etc: ACK zero-length */
            ep0_len = 0;
            pma_u16(2, 0);
            ep_set_stat(0, TX_VALID, 0, 1, 0);
        }
    } else if ((bm & 0x60) == 0x20) {
        /* HID class. SET_REPORT has an OUT data stage; ACK only after that. */
        if (req == 0x01 && (bm & 0x80)) {
            for (int i = 0; i < 8; i++) ep0_buf[i] = 0;
            ep0_send(ep0_buf, 8, wlen);
        } else if ((bm & 0x80) == 0 && wlen > 0) {
            ep0_expect_out = 1;
        } else {
            ep0_len = 0;
            ep0_sent = 0;
            pma_u16(2, 0);
            ep_set_stat(0, TX_VALID, 0, 1, 0);
        }
    } else {
        ep0_stall();
    }
}

static void usb_poll(void) {
    uint16_t istr = (uint16_t)USB_ISTR;
    if (istr & ISTR_RESET) {
        USB_ISTR = (uint16_t)~ISTR_RESET;
        usb_reset();
        return;
    }
    if (istr & ISTR_CTR) {
        uint8_t ep = (uint8_t)(istr & ISTR_EPID);
        if (istr & ISTR_DIR) {
            if (USB_EP(ep) & EP_SETUP) handle_setup();
            else if (ep == 2) raw_out();
            else if (ep == 0 && ep0_expect_out) {
                ep_clear_ctr_rx(0);
                ep0_expect_out = 0;
                ep0_len = 0;
                ep0_sent = 0;
                pma_u16(2, 0);
                ep_set_stat(0, TX_VALID, RX_VALID, 1, 1);
            } else {
                ep_clear_ctr_rx(ep);
                ep_set_stat(ep, 0, RX_VALID, 0, 1);
            }
        } else {
            ep_clear_ctr_tx(ep);
            if (ep == 0) {
                if (address_pending) {
                    USB_DADDR = DADDR_EF | address_pending;
                    address_pending = 0;
                }
                if (ep0_sent < ep0_len) ep0_send_chunk();
                else ep_set_stat(0, TX_NAK, 0, 1, 0);
            } else if (ep == 1) {
                ep1_busy = 0;
            } else if (ep == 2) {
                raw_in_done();
            }
        }
    }
}

static void usb_hw_init(void) {
    gpio_enable(GPIOA);
    /* Power the USB block down first so it releases D+, then hold D+ low. */
    RCC_APB1ENR |= (1u << 23);
    USB_CNTR = CNTR_PDWN;
    pin_mode(GPIOA, 12, 2, 0);
    pin_set(GPIOA, 12, 0);
    pin_mode(GPIOA, 11, 0, 1);
    delay_ms(80);
    USB_CNTR = CNTR_PDWN | CNTR_FRES;
    USB_CNTR = CNTR_FRES; /* exit power-down, keep the reset */
    delay_ms(2);
    USB_CNTR = 0;
    USB_ISTR = 0;
    USB_CNTR = CNTR_CTRM | CNTR_RESETM;
    USB_BTABLE = 0;
    usb_reset();
    /* USB now owns the pins and enables the internal D+ pull-up. */
    pin_mode(GPIOA, 12, 0, 1);
    pin_mode(GPIOA, 11, 0, 1);
}

/* Stock firmware: drive B4, A8, A2 low one at a time.
 * Read A5 A6 A7 B2 B1 A3 A2 with pull-ups. Low means pressed.
 * A2 is both a drive pin and a read pin, so that crossing is ignored.
 */
static const uint32_t strobe_port[3] = { GPIOB, GPIOA, GPIOA };
static const int strobe_pin[3] = { 4, 8, 2 };
static const uint32_t sense_port[7] = { GPIOA, GPIOA, GPIOA, GPIOB, GPIOB, GPIOA, GPIOA };
static const int sense_pin[7] = { 5, 6, 7, 2, 1, 3, 2 };

#define DEMCR      REG32(0xE000EDFC)
#define DWT_CTRL   REG32(0xE0001000)
#define DWT_CYCCNT REG32(0xE0001004)
static int dwt_ok;

static int dwt_init(void) {
    DEMCR |= (1u << 24);
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;
    for (volatile uint32_t i = 0; i < 50u; i++) { }
    return DWT_CYCCNT > 10u;
}

/* PB9 addressable LEDs. Times are in 72 MHz cycles, measured from the pin write. */
static void ws_byte(uint32_t value) {
    uint32_t cyccnt = 0xE0001004u;
    uint32_t bsrr = GPIOB + 0x10u;
    __asm volatile (
        "mov r4, %[val]\n"
        "movs r5, #8\n"
        "1:\n"
        "movs r0, #0x200\n"          /* PB9 high */
        "str r0, [%[bsrr]]\n"
        "ldr r2, [%[cyc]]\n"
        "tst r4, #0x80\n"
        "bne 3f\n"
        "2:\n"                        /* 0-bit high ~0.40 us */
        "ldr r3, [%[cyc]]\n"
        "subs r3, r3, r2\n"
        "cmp r3, #24\n"
        "bcc 2b\n"
        "mov r0, #0x02000000\n"      /* PB9 low */
        "str r0, [%[bsrr]]\n"
        "ldr r2, [%[cyc]]\n"
        "6:\n"
        "ldr r3, [%[cyc]]\n"
        "subs r3, r3, r2\n"
        "cmp r3, #56\n"
        "bcc 6b\n"
        "b 5f\n"
        "3:\n"                        /* 1-bit high ~0.80 us */
        "ldr r3, [%[cyc]]\n"
        "subs r3, r3, r2\n"
        "cmp r3, #52\n"
        "bcc 3b\n"
        "mov r0, #0x02000000\n"
        "str r0, [%[bsrr]]\n"
        "ldr r2, [%[cyc]]\n"
        "4:\n"
        "ldr r3, [%[cyc]]\n"
        "subs r3, r3, r2\n"
        "cmp r3, #28\n"
        "bcc 4b\n"
        "5:\n"
        "lsls r4, r4, #1\n"
        "subs r5, r5, #1\n"
        "bne 1b\n"
        :
        : [val] "r"(value), [cyc] "r"(cyccnt), [bsrr] "r"(bsrr)
        : "r0", "r2", "r3", "r4", "r5", "cc", "memory"
    );
}

static void lights_on(void) {
    if (!dwt_ok) return;
    gpio_enable(GPIOB);
    pin_mode(GPIOB, 9, 3, 0);
    pin_set(GPIOB, 9, 0);
    delay_ms(1);
    __asm volatile ("cpsid i" ::: "memory");
    for (int led = 0; led < 16; led++) {
        ws_byte(24); /* green */
        ws_byte(8);  /* red */
        ws_byte(4);  /* blue */
    }
    __asm volatile ("cpsie i" ::: "memory");
    pin_set(GPIOB, 9, 0);
}

/* PB4 is NJTRST until JTAG is turned off. The blank column is on PB4. */
#define AFIO_MAPR REG32(0x40010004)

/* Positive steps are counter-clockwise: direction 0 in the Vial encoder map.
 * 0 big / left PB6+PB5, 1 top right PA0+PA1, 2 bottom right PB12+PB13.
 */
static const uint32_t enc_a_port[3] = { GPIOB, GPIOA, GPIOB };
static const int enc_a_pin[3] = { 6, 0, 12 };
static const uint32_t enc_b_port[3] = { GPIOB, GPIOA, GPIOB };
static const int enc_b_pin[3] = { 5, 1, 13 };
static uint8_t enc_prev[3];
static int8_t enc_acc[3];

static const int8_t enc_dir[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0
};

static void matrix_init(void) {
    gpio_enable(GPIOA);
    gpio_enable(GPIOB);
    AFIO_MAPR = (2u << 24);
    for (int i = 0; i < 7; i++) pullup(sense_port[i], sense_pin[i]);
    for (int i = 0; i < 3; i++) pullup(strobe_port[i], strobe_pin[i]);
    for (int i = 0; i < 3; i++) {
        pullup(enc_a_port[i], enc_a_pin[i]);
        pullup(enc_b_port[i], enc_b_pin[i]);
        uint8_t s = 0;
        if (pin_get(enc_a_port[i], enc_a_pin[i])) s |= 1u;
        if (pin_get(enc_b_port[i], enc_b_pin[i])) s |= 2u;
        enc_prev[i] = s;
        enc_acc[i] = 0;
    }
}

/* One detent returns a character. 0 means no new turn. */
static uint8_t encoder_poll(void) {
    for (int i = 0; i < 3; i++) {
        uint8_t s = 0;
        if (pin_get(enc_a_port[i], enc_a_pin[i])) s |= 1u;
        if (pin_get(enc_b_port[i], enc_b_pin[i])) s |= 2u;
        enc_acc[i] += enc_dir[(enc_prev[i] << 2) | s];
        enc_prev[i] = s;
        if (enc_acc[i] >= 4) {
            enc_acc[i] = 0;
            return hid_of(map_at(enc_off(0, i, 0)));
        }
        if (enc_acc[i] <= -4) {
            enc_acc[i] = 0;
            return hid_of(map_at(enc_off(0, i, 1)));
        }
    }
    return 0;
}

static uint8_t scan_key(void) {
    uint8_t found = 0;
    for (int s = 0; s < 3; s++) {
        pin_mode(strobe_port[s], strobe_pin[s], 2, 0);
        pin_set(strobe_port[s], strobe_pin[s], 0);
        for (volatile int d = 0; d < 200; d++) { }
        for (int c = 0; c < 7; c++) {
            if (strobe_port[s] == sense_port[c] && strobe_pin[s] == sense_pin[c]) continue;
            if (!pin_get(sense_port[c], sense_pin[c])) {
                uint8_t u = hid_of(map_at(key_off(0, s, c)));
                if (u && !found) found = u;
            }
        }
        pullup(strobe_port[s], strobe_pin[s]);
    }
    return found;
}

static int send_usage(uint8_t usage) {
    uint8_t rep[8] = { 0 };
    rep[2] = usage;
    if (!hid_send(rep)) return 0;
    uint32_t start = ms_ticks;
    while (ep1_busy && (ms_ticks - start) < 40u) usb_poll();
    return 1;
}

int main(void) {
    SCB_VTOR = 0x08004000u;
    /* The bootloader leaves its USB interrupt armed. Drop every IRQ. */
    NVIC_ICER0 = 0xFFFFFFFFu;
    NVIC_ICER1 = 0xFFFFFFFFu;
    NVIC_ICPR0 = 0xFFFFFFFFu;
    NVIC_ICPR1 = 0xFFFFFFFFu;
    __asm volatile ("cpsie i" ::: "memory");

    /* Disconnect before the clock switch so the host drops the bootloader. */
    RCC_APB2ENR |= (1u << 0) | (1u << 2);
    RCC_APB1ENR |= (1u << 23);
    USB_CNTR = CNTR_PDWN;

    clock_init();
    dwt_ok = dwt_init();
    SYST_RVR = 72000u - 1u;
    SYST_CVR = 0;
    SYST_CSR = 7u; /* enable, tickint, processor clock */
    matrix_init();
    keymap_reset();
    lights_on();
    usb_hw_init();

    uint8_t phase = 0;
    uint8_t saw_config = 0;
    uint32_t next = 0;
    uint8_t last = 0;
    uint32_t stable = 0;

    for (;;) {
        usb_poll();
        if (!configured) {
            saw_config = 0;
            continue;
        }
        if (!saw_config) {
            saw_config = 1;
            next = ms_ticks + 300u; /* let the host start polling */
            phase = 0;
        }

        if (phase < 4 && (int32_t)(ms_ticks - next) >= 0 && !ep1_busy) {
            uint8_t seq[4] = { 0x0B, 0x00, 0x0C, 0x00 }; /* h, release, i, release */
            if (send_usage(seq[phase])) {
                phase++;
                next = ms_ticks + 60u;
            }
            continue;
        }

        if (phase < 4) continue;

        uint8_t turned = encoder_poll();
        if (turned && !ep1_busy) {
            if (send_usage(turned)) send_usage(0);
            continue;
        }

        uint8_t now = scan_key();
        if (now == last) {
            stable = ms_ticks;
        } else if ((ms_ticks - stable) > 15u && !ep1_busy) {
            if (send_usage(now)) {
                last = now;
                stable = ms_ticks;
            }
        }
    }
}

void Reset_Handler(void);
void Default_Handler(void) { for (;;) { } }

extern uint32_t _etext, _sdata, _edata, _sbss, _ebss;

__attribute__((used)) static void reset_init(void) {
    uint32_t *src = &_etext;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;
    SCB_VTOR = 0x08004000u;
    main();
    for (;;) { }
}

__attribute__((naked)) void Reset_Handler(void) {
    __asm volatile (
        "movw r0, #0x5000\n"
        "movt r0, #0x2000\n"
        "mov sp, r0\n"
        "bl reset_init\n"
        "b .\n"
    );
}

__attribute__((section(".isr_vector"), used, aligned(4)))
const void *vectors[] = {
    (void *)0x20005000, /* 0 initial stack */
    Reset_Handler,      /* 1 Reset */
    Default_Handler,    /* 2 NMI */
    Default_Handler,    /* 3 HardFault */
    Default_Handler,    /* 4 MemManage */
    Default_Handler,    /* 5 BusFault */
    Default_Handler,    /* 6 UsageFault */
    0, 0, 0, 0,         /* 7-10 reserved */
    0,                  /* 11 SVCall */
    0,                  /* 12 Debug */
    0,                  /* 13 reserved */
    0,                  /* 14 PendSV */
    SysTick_Handler,    /* 15 SysTick */
};
