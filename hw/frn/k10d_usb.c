/*
 * Fujitsu MB86S02 USB 2.0 High-Speed Device Controller (HDC) at 0x68000000
 * for the Pentax K10D QEMU board (opt-in via FRN_USB_SOCK=<unix_socket_path>).
 *
 * Register map & bit semantics verified directly from K10D stock USB driver
 * (cpu/src/usb/usb_hdc_ctrl.c, usb_tx_ep.c, usb_rx_ep.c, usb_xfer_buf.c,
 *  and ROM tables 0x105b8cac..0x105b8d34 & 0x105b6f00..0x105b72e0):
 *   +0x00 CONF     (bit2=irq_en, bit3=soft_reset W1S self-clearing, bit16=epbuf_cfg_en)
 *   +0x04 MODE     (bits1..0=speed 0=HS/1=FS, bit5=soft_disconn, bit14=phy_pd,
 *                   bits31..24=bus_irq_mask active-low: bit28=bus_reset, bit27=setup)
 *   +0x08 INTS     (bit15=phy_busy, bits17..16=speed 0x10000=FS/0x20000=HS,
 *                   bit27=setup_irq W0C, bit28=bus_reset_irq W0C)
 *   +0x0C EPINTEN  (bits3..0=EP0..3 irq mask active-low)
 *   +0x10 EPINTS   (bits3..0=EP0..3 pending irq)
 *   +0x14 DMACTRL  (bit1/bit2=reset, bit17=0x20000 EP1 IN DMA enable,
 *                   bit18=0x40000 EP2 OUT DMA enable; usb_dma_channel.c @ 0x104ab006)
 *   +0x24 DMA_IN_LEN (exact EP1 IN DMA byte length)
 *   +0x28 DMA_OUT_LEN (exact EP2 OUT DMA byte length)
 *   +0x70 EP0_CMD  (bits6..0=EP0 OUT len, bits14..8=EP0 IN len)
 *   +0x78 EP1_CMD  (bits10..0=EP1 IN len)
 *   +0x80 EP2_CMD  (bits10..0=EP2 OUT len)
 *   +0x88 EP3_CMD  (bits10..0=EP3 IN len)
 *   +0xF0 F0       (USB device address; hardware-managed on MB86S02)
 *   +0x100/+0x104  EP0 CTRL/STAT (ROM ctrl idx0/2 @ 0x105b6ed4/0x105b6f1c,
 *                  stat idx0/2 @ 0x105b70ac/0x105b70dc via SDRAM 0x80010610/0x80010624
 *                  <- ROM 0x1001e308/0x1001e31c & usb_hdc_mgr_init @ 0x104aba3e:
 *                  CTRL reset_val=OR[7..17]=0x00e70000 per usb_ep_ctrl_reg_new @ 0x104aa8dc,
 *                  b0=IN_RST, b1=OUT_RST, b2(0x04)=STALL, b16(0x10000)=IN IRQ mask active-low;
 *                  STAT W0C set_mask=0x00e70000, OUT rdy/rel=0x10 irq=0x20000 (unmasked),
 *                  IN commit=0x08 irq=0x10000 per usb_rx_ep_start_xfer @ 0x104ac69a)
 *   +0x108/+0x10C  EP1 Bulk IN  CTRL/STAT (idx3 @ 0x105b6f64/0x105b710c:
 *                  CTRL reset_val=OR[7..17]=0x00ff0000 b0=RST b1=STALL b16=PIO mask b19=DMA mask;
 *                  STAT set_mask=0x00ff0000 IN commit=0x04 PIO irq=0x10000 DMA irq=0x80000)
 *   +0x110/+0x114  EP2 Bulk OUT CTRL/STAT (idx1 @ 0x105b6fac/0x105b713c:
 *                  CTRL reset_val=OR[7..17]=0x00ff6000 (entries [4..6]=0x200/0x400/0x800 are
 *                  excluded from reset_val per usb_ep_ctrl_reg_new @ 0x104aa8dc:40-57)
 *                  b0=RST b1=STALL b16=PIO mask b19=DMA mask;
 *                  STAT set_mask=0x00ff6000 OUT rdy/rel=0x08 PIO irq=0x10000 DMA irq=0x80000)
 *   +0x118/+0x11C  EP3 Int  IN  CTRL/STAT (idx4 @ 0x105b6ff4/0x105b716c:
 *                  CTRL reset_val=OR[7..17]=0x00f70000 b0=RST b1=STALL b16=PIO mask;
 *                  STAT set_mask=0x00ff0000 IN commit=0x04 irq=0x10000)
 *   +0x180..+0x183 EP0 IN  FIFO (write 1/2/4B big-endian)
 *   +0x184..+0x187 EP1 IN  FIFO (write 1/2/4B big-endian)
 *   +0x18C..+0x18F EP3 IN  FIFO (write 1/2/4B big-endian)
 *   +0x1C0..+0x1C3 EP0 OUT FIFO (read  1/2/4B big-endian)
 *   +0x1C8..+0x1CB EP2 OUT FIFO (read  1/2/4B big-endian)
 *   +0x200..+0x210 EPBUF[0..4]
 *   +0x400         DMA_IN_ALIGNED (4-byte-aligned EP1 IN DMA length)
 *
 * Host wire protocol on FRN_USB_SOCK (non-blocking UNIX SOCK_STREAM):
 *   4-byte header: [type:1][ep:1][len_lo:1][len_hi:1] + payload[len]
 *   Host -> Device:
 *     0x01 MSG_BUS_RESET (len=0)
 *     0x02 MSG_SETUP     (ep=0, len=8, 8-byte USB SETUP packet)
 *     0x03 MSG_BULK_OUT  (ep=2, len=0..512)
 *     0x04 MSG_EP0_OUT   (ep=0, len=0..64)
 *   Device -> Host:
 *     0x81 MSG_CONNECT   (ep=0, len=1, speed: 1=FS 2=HS)
 *     0x82 MSG_EP0_IN    (ep=0, len=0..64)
 *     0x83 MSG_BULK_IN   (ep=1, len=0..512)
 *     0x84 MSG_INT_IN    (ep=3, len=0..64)
 *     0x85 MSG_STALL     (ep=N, len=0)
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "k10d_usb.h"
#include "k10d_prime_irq.h"
#include "hw/frn/frn_env.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>

#define USB_MSG_BUS_RESET  0x01
#define USB_MSG_SETUP      0x02
#define USB_MSG_BULK_OUT   0x03
#define USB_MSG_EP0_OUT    0x04

#define USB_MSG_CONNECT    0x81
#define USB_MSG_EP0_IN     0x82
#define USB_MSG_BULK_IN    0x83
#define USB_MSG_INT_IN     0x84
#define USB_MSG_STALL      0x85

#define USB_MAX_PKT        1024
#define USB_Q_DEPTH        64

typedef struct {
    uint8_t  type;
    uint8_t  ep;
    uint16_t len;
    uint8_t  data[USB_MAX_PKT];
} UsbQueuedPkt;

typedef struct {
    int listen_fd;
    int client_fd;
    char sock_path[256];
    int log_on;

    /* Non-blocking host receive reassembly */
    uint8_t  rx_hdr[4];
    size_t   rx_hdr_pos;
    uint8_t  rx_pay[USB_MAX_PKT];
    size_t   rx_pay_pos;
    uint16_t rx_pay_len;

    /* Queues for host -> device packets */
    UsbQueuedPkt ep0_q[USB_Q_DEPTH];
    int ep0_q_head, ep0_q_tail;
    UsbQueuedPkt ep2_q[USB_Q_DEPTH];
    int ep2_q_head, ep2_q_tail;

    /* Global HDC registers */
    uint32_t conf;
    uint32_t mode;
    uint32_t ints;
    uint32_t epinten;
    uint32_t dev_addr;
    uint8_t  dev_config;
    uint32_t epbuf[5];
    uint32_t raw_regs[0x400]; /* fallback backing for unmodeled offsets */

    /* Endpoint ctrl/stat */
    uint32_t ep_ctrl[4];
    uint32_t ep_stat[4];

    /* Active OUT packet buffers (host -> device) */
    uint8_t  ep0_out_buf[USB_MAX_PKT];
    uint16_t ep0_out_len, ep0_out_pos;
    int      ep0_out_busy;

    uint8_t  ep2_out_buf[USB_MAX_PKT];
    uint16_t ep2_out_len, ep2_out_pos;
    int      ep2_out_busy;

    /* Active IN packet buffers (device -> host) */
    uint8_t  ep0_in_buf[USB_MAX_PKT];
    uint16_t ep0_in_len;

    uint8_t  ep1_in_buf[USB_MAX_PKT];
    uint16_t ep1_in_len;

    uint8_t  ep3_in_buf[USB_MAX_PKT];
    uint16_t ep3_in_len;

    /* USB 2.0 TRSTRCY reset recovery holdoff (emulated instructions) */
    uint32_t reset_hold_ticks;

    /* EP1 Bulk IN DMA state (usb_dma_channel_start_rx @ 0x104ab006) */
    uint32_t dma_ctrl;
    uint32_t dma_in_len;
    uint32_t dma_in_aligned;
    uint32_t dma_in_pos;
    uint32_t dma_in_written;
    int      dma_in_active;

    int connected_sent;

    /* K100D compact 0x73000000 mode + Bulk OUT DMA state (K10D EP2 / K100D EP1) */
    int      k100d_mode;
    uint8_t *k100d_sdram;
    uint32_t k100d_sdram_size;
    uint32_t dma_ep_sel;
    uint32_t dma_out_len;
    uint32_t dma_out_pos;
    uint32_t dma_out_read;
    uint32_t dma_out_dst;
    int      dma_out_active;
} K10dUsbState;

static K10dUsbState g_usb;
int k10d_usb_active = 0;
static uint32_t usb_tick_div = 0;

static inline void usb_update_irq_bit(void)
{
    if (!g_usb.k100d_mode) {
        k10d_dev_irq_set(K10D_DEV_IRQ_USB, k10d_usb_irq48());
    }
}

static void usb_cleanup_sock(void)
{
    if (g_usb.client_fd >= 0) {
        close(g_usb.client_fd);
        g_usb.client_fd = -1;
    }
    if (g_usb.listen_fd >= 0) {
        close(g_usb.listen_fd);
        g_usb.listen_fd = -1;
    }
    if (g_usb.sock_path[0]) {
        unlink(g_usb.sock_path);
    }
}

static void usb_send_msg(uint8_t type, uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (g_usb.client_fd < 0) {
        return;
    }
    uint8_t hdr[4] = { type, ep, (uint8_t)(len & 0xff), (uint8_t)(len >> 8) };
    size_t total = 4 + ((len > 0 && data) ? len : 0);
    uint8_t frame[4 + USB_MAX_PKT];
    memcpy(frame, hdr, 4);
    if (len > 0 && data) {
        memcpy(frame + 4, data, len);
    }
    size_t off = 0;
    while (off < total) {
        ssize_t n = send(g_usb.client_fd, frame + off, total - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += (size_t)n;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            continue;
        } else {
            if (g_usb.log_on) {
                fprintf(stderr, "[usb] host disconnected on send (%s)\n", strerror(errno));
            }
            close(g_usb.client_fd);
            g_usb.client_fd = -1;
            g_usb.connected_sent = 0;
            break;
        }
    }
}

static int usb_try_hw_std_req(const uint8_t *s, uint16_t len)
{
    /* Fujitsu MB86S02 USB 2.0 HDC hardware Chapter-9 auto-responder.
     * Verified from stock usb_device_mgr_build_get_desc_req @ 0x104b1fec:
     * stock only registers CPU handlers for GET_DESCRIPTOR (0x06) and class
     * requests (0x64/0x66/0x67/0xfe/0xff); any other SETUP reaching the CPU
     * hits fallback cls_105d70c8/cls_105d70f0 and STALLs, and stock never
     * writes reg_f0 (0x680000f0). The MB86S02 silicon handles SET_ADDRESS,
     * SET_CONFIGURATION, GET_CONFIGURATION, GET_STATUS, CLEAR/SET_FEATURE,
     * and GET/SET_INTERFACE directly in hardware without raising SETUP_INT. */
    if (len != 8u || (s[0] & 0x60u) != 0x00u) {
        return 0;
    }
    uint8_t bm = s[0];
    uint8_t req = s[1];
    uint16_t wval = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
    switch (req) {
    case 0x05u: /* SET_ADDRESS */
        if (bm != 0x00u) return 0;
        g_usb.dev_addr = (uint32_t)(wval & 0x7fu);
        usb_send_msg(USB_MSG_EP0_IN, 0, NULL, 0);
        if (g_usb.log_on) {
            fprintf(stderr, "[usb] HW auto SET_ADDRESS=%u\n", g_usb.dev_addr);
        }
        return 1;
    case 0x09u: /* SET_CONFIGURATION */
        if (bm != 0x00u) return 0;
        g_usb.dev_config = (uint8_t)(wval & 0xffu);
        usb_send_msg(USB_MSG_EP0_IN, 0, NULL, 0);
        if (g_usb.log_on) {
            fprintf(stderr, "[usb] HW auto SET_CONFIGURATION=%u\n", g_usb.dev_config);
        }
        return 1;
    case 0x08u: /* GET_CONFIGURATION */
        if (bm != 0x80u) return 0;
        usb_send_msg(USB_MSG_EP0_IN, 0, &g_usb.dev_config, 1);
        return 1;
    case 0x00u: /* GET_STATUS */
        if (bm != 0x80u && bm != 0x81u && bm != 0x82u) return 0;
        {
            uint8_t st[2] = { (bm == 0x80u) ? 0x01u : 0x00u, 0x00u };
            usb_send_msg(USB_MSG_EP0_IN, 0, st, 2);
        }
        return 1;
    case 0x01u: /* CLEAR_FEATURE */
    case 0x03u: /* SET_FEATURE */
        if (bm != 0x00u && bm != 0x01u && bm != 0x02u) return 0;
        usb_send_msg(USB_MSG_EP0_IN, 0, NULL, 0);
        return 1;
    case 0x0au: /* GET_INTERFACE */
        if (bm != 0x81u) return 0;
        {
            uint8_t alt = 0;
            usb_send_msg(USB_MSG_EP0_IN, 0, &alt, 1);
        }
        return 1;
    case 0x0bu: /* SET_INTERFACE */
        if (bm != 0x01u) return 0;
        usb_send_msg(USB_MSG_EP0_IN, 0, NULL, 0);
        return 1;
    default:
        return 0;
    }
}

static void k100d_usb_dma_out_drain(void)
{
    if (!g_usb.k100d_mode || !g_usb.dma_out_active || !g_usb.k100d_sdram) {
        return;
    }
    uint32_t m = g_usb.k100d_sdram_size - 1u;
    while (g_usb.dma_out_active && (g_usb.ep2_out_busy || g_usb.ep2_q_head != g_usb.ep2_q_tail)) {
        if (!g_usb.ep2_out_busy) {
            UsbQueuedPkt *p = &g_usb.ep2_q[g_usb.ep2_q_head];
            g_usb.ep2_q_head = (g_usb.ep2_q_head + 1) % USB_Q_DEPTH;
            memcpy(g_usb.ep2_out_buf, p->data, p->len);
            g_usb.ep2_out_len = p->len;
            g_usb.ep2_out_pos = 0;
            g_usb.ep2_out_busy = 1;
        }
        while (g_usb.ep2_out_pos < g_usb.ep2_out_len && g_usb.dma_out_pos < g_usb.dma_out_len) {
            uint32_t da = (g_usb.dma_out_dst + g_usb.dma_out_pos) & m;
            g_usb.k100d_sdram[da] = g_usb.ep2_out_buf[g_usb.ep2_out_pos++];
            g_usb.dma_out_pos++;
        }
        if (g_usb.ep2_out_pos >= g_usb.ep2_out_len) {
            g_usb.ep2_out_busy = 0;
            g_usb.ep2_out_len = 0;
            g_usb.ep2_out_pos = 0;
            g_usb.ep_stat[1] &= ~0x00010008u;
        }
        if (g_usb.dma_out_pos >= g_usb.dma_out_len) {
            g_usb.dma_out_active = 0;
            g_usb.ep_stat[1] |= 0x00080000u; /* EP1 Bulk OUT DMA complete IRQ */
            if (g_usb.log_on) {
                fprintf(stderr, "[k100d-usb] DMA EP1 BULK_OUT done len=%u -> 0x%08x\n",
                        g_usb.dma_out_len, g_usb.dma_out_dst);
            }
            break;
        }
    }
}

static void usb_deliver_next_ep0(void)
{
    uint32_t rst_bit = g_usb.k100d_mode ? 0x08000000u : 0x10000000u;
    while (!g_usb.ep0_out_busy && g_usb.ep0_q_head != g_usb.ep0_q_tail) {
        /* Hold packets queued behind BUS_RESET until BOTH:
         *  (1) firmware has W0C-acked BUS_RESET, AND
         *  (2) deterministic emulated-time USB 2.0 TRSTRCY holdoff has elapsed. */
        if (g_usb.reset_hold_ticks > 0u || (g_usb.ints & rst_bit) != 0u) {
            return;
        }
        UsbQueuedPkt *p = &g_usb.ep0_q[g_usb.ep0_q_head];
        g_usb.ep0_q_head = (g_usb.ep0_q_head + 1) % USB_Q_DEPTH;
        if (p->type == USB_MSG_BUS_RESET) {
            if (g_usb.k100d_mode) {
                /* K100D +0x04: bits 17:16 == 0 means High Speed (0x1011c376), bit 27 = BUS_RESET */
                g_usb.ints = (g_usb.ints & ~0x3f030000u) | 0x08000000u;
                g_usb.dma_out_active = 0;
            } else {
                g_usb.ints = (g_usb.ints & ~0x30000u) | 0x20000u | 0x10000000u; /* HS + BUS_RESET */
            }
            g_usb.reset_hold_ticks = 600000u; /* ~18 ms @ 33 MHz emulated FR30 time (TRSTRCY >= 10 ms) */
            g_usb.dev_addr = 0;
            g_usb.dev_config = 0;
            g_usb.ep0_in_len = g_usb.ep1_in_len = g_usb.ep3_in_len = 0;
            g_usb.ep0_out_busy = g_usb.ep2_out_busy = 0;
            g_usb.ep2_q_head = g_usb.ep2_q_tail = 0;
            g_usb.dma_in_active = 0;
            g_usb.dma_out_active = 0;
            g_usb.ep_stat[0] = 0;
            g_usb.ep_stat[1] = 0;
            g_usb.ep_stat[2] = 0;
            g_usb.ep_stat[3] = 0;
            if (g_usb.log_on) {
                fprintf(stderr, "[usb] delivered BUS_RESET (INTS=0x%08x)\n", g_usb.ints);
            }
            usb_update_irq_bit();
            return;
        }
        if (p->type == USB_MSG_SETUP && usb_try_hw_std_req(p->data, p->len)) {
            continue;
        }
        memcpy(g_usb.ep0_out_buf, p->data, p->len);
        g_usb.ep0_out_len = p->len;
        g_usb.ep0_out_pos = 0;
        g_usb.ep0_out_busy = 1;
        if (g_usb.k100d_mode) {
            if (p->type == USB_MSG_SETUP) {
                g_usb.ep_stat[0] |= 0x10u;       /* EP0 OUT PKT_RDY */
                g_usb.ints |= 0x04000000u;       /* SETUP_INT (bit 26) */
            } else {
                g_usb.ep_stat[0] |= 0x00020010u; /* EP0 OUT IRQ (0x20000) + PKT_RDY (0x10) */
            }
        } else {
            g_usb.ep_stat[0] |= 0x00020010u; /* EP0 OUT IRQ (0x20000) + PKT_RDY (0x10) */
            if (p->type == USB_MSG_SETUP) {
                g_usb.ints |= 0x08000000u;   /* SETUP_INT */
            }
        }
        if (g_usb.log_on) {
            fprintf(stderr, "[usb] delivered EP0 %s len=%u\n",
                    p->type == USB_MSG_SETUP ? "SETUP" : "OUT", p->len);
        }
        usb_update_irq_bit();
        return;
    }
}

static void usb_deliver_next_ep2(void)
{
    if (g_usb.k100d_mode && g_usb.dma_out_active) {
        k100d_usb_dma_out_drain();
        return;
    }
    if (g_usb.ep2_out_busy || g_usb.ep2_q_head == g_usb.ep2_q_tail) {
        return;
    }
    UsbQueuedPkt *p = &g_usb.ep2_q[g_usb.ep2_q_head];
    g_usb.ep2_q_head = (g_usb.ep2_q_head + 1) % USB_Q_DEPTH;
    memcpy(g_usb.ep2_out_buf, p->data, p->len);
    g_usb.ep2_out_len = p->len;
    g_usb.ep2_out_pos = 0;
    g_usb.ep2_out_busy = 1;
    if (g_usb.k100d_mode) {
        g_usb.ep_stat[1] |= 0x00010008u; /* K100D EP1 Bulk OUT IRQ (0x10000) + PKT_RDY (0x08) */
    } else {
        g_usb.ep_stat[2] |= 0x00010008u; /* K10D EP2 Bulk OUT IRQ (0x10000) + PKT_RDY (0x08) */
    }
    if (g_usb.log_on) {
        fprintf(stderr, "[usb] delivered %s BULK_OUT len=%u\n",
                g_usb.k100d_mode ? "EP1" : "EP2", p->len);
    }
    usb_update_irq_bit();
}

static void usb_enqueue_host_pkt(uint8_t type, uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (type == USB_MSG_BULK_OUT) {
        int next = (g_usb.ep2_q_tail + 1) % USB_Q_DEPTH;
        if (next != g_usb.ep2_q_head) {
            UsbQueuedPkt *q = &g_usb.ep2_q[g_usb.ep2_q_tail];
            q->type = type;
            q->ep = ep;
            q->len = len;
            if (len) memcpy(q->data, data, len);
            g_usb.ep2_q_tail = next;
        }
        usb_deliver_next_ep2();
    } else {
        int next = (g_usb.ep0_q_tail + 1) % USB_Q_DEPTH;
        if (next != g_usb.ep0_q_head) {
            UsbQueuedPkt *q = &g_usb.ep0_q[g_usb.ep0_q_tail];
            q->type = type;
            q->ep = ep;
            q->len = len;
            if (len) memcpy(q->data, data, len);
            g_usb.ep0_q_tail = next;
        }
        usb_deliver_next_ep0();
    }
}

static void usb_poll_socket(void)
{
    if (g_usb.listen_fd < 0) {
        return;
    }
    if (g_usb.client_fd < 0) {
        int cfd = accept(g_usb.listen_fd, NULL, NULL);
        if (cfd >= 0) {
            int fl = fcntl(cfd, F_GETFL, 0);
            fcntl(cfd, F_SETFL, fl | O_NONBLOCK);
            g_usb.client_fd = cfd;
            g_usb.rx_hdr_pos = 0;
            g_usb.rx_pay_pos = 0;
            g_usb.connected_sent = 0;
            if (g_usb.log_on) {
                fprintf(stderr, "[usb] host connected on %s\n", g_usb.sock_path);
            }
            /* If firmware already enabled D+ pull-up, notify host */
            bool pullup = g_usb.k100d_mode
                ? ((g_usb.mode & 0x0020u) == 0u)
                : ((g_usb.mode & 0x4020u) == 0u && (g_usb.conf & 0x04u));
            if (pullup) {
                uint8_t sp = (g_usb.mode & 1) ? 1 : 2;
                usb_send_msg(USB_MSG_CONNECT, 0, &sp, 1);
                g_usb.connected_sent = 1;
            }
        }
    }
    if (g_usb.client_fd < 0) {
        return;
    }
    for (int iter = 0; iter < 32; iter++) {
        if (g_usb.rx_hdr_pos < 4) {
            ssize_t n = recv(g_usb.client_fd, g_usb.rx_hdr + g_usb.rx_hdr_pos,
                             4 - g_usb.rx_hdr_pos, 0);
            if (n > 0) {
                g_usb.rx_hdr_pos += (size_t)n;
                if (g_usb.rx_hdr_pos == 4) {
                    g_usb.rx_pay_len = (uint16_t)g_usb.rx_hdr[2] | ((uint16_t)g_usb.rx_hdr[3] << 8);
                    if (g_usb.rx_pay_len > USB_MAX_PKT) {
                        g_usb.rx_pay_len = USB_MAX_PKT;
                    }
                    g_usb.rx_pay_pos = 0;
                    if (g_usb.rx_pay_len == 0) {
                        usb_enqueue_host_pkt(g_usb.rx_hdr[0], g_usb.rx_hdr[1], NULL, 0);
                        g_usb.rx_hdr_pos = 0;
                    }
                }
            } else if (n == 0) {
                if (g_usb.log_on) {
                    fprintf(stderr, "[usb] host closed connection\n");
                }
                close(g_usb.client_fd);
                g_usb.client_fd = -1;
                g_usb.connected_sent = 0;
                break;
            } else {
                break; /* EAGAIN */
            }
        } else {
            ssize_t n = recv(g_usb.client_fd, g_usb.rx_pay + g_usb.rx_pay_pos,
                             g_usb.rx_pay_len - g_usb.rx_pay_pos, 0);
            if (n > 0) {
                g_usb.rx_pay_pos += (size_t)n;
                if (g_usb.rx_pay_pos == g_usb.rx_pay_len) {
                    usb_enqueue_host_pkt(g_usb.rx_hdr[0], g_usb.rx_hdr[1],
                                         g_usb.rx_pay, g_usb.rx_pay_len);
                    g_usb.rx_hdr_pos = 0;
                    g_usb.rx_pay_pos = 0;
                }
            } else if (n == 0) {
                close(g_usb.client_fd);
                g_usb.client_fd = -1;
                g_usb.connected_sent = 0;
                break;
            } else {
                break;
            }
        }
    }
    usb_deliver_next_ep0();
    usb_deliver_next_ep2();
}

static uint32_t usb_compute_epints(void)
{
    uint32_t v = 0;
    /* Stock EPx_CTRL active-low IRQ masks (1=masked, 0=unmasked), from ROM
     * ctrl tables 0x105b6ed4..0x105b6ff4 & usb_rx_ep_on_irq @ 0x104ac522 /
     * usb_tx_ep_on_irq @ 0x104ac132 / cls_106210ec @ 0x10534d84:
     *   bit16 (0x00010000): ctrl[0xe] masks stat[8] (0x00010000) on EP0 IN, EP1, EP2, EP3
     *   bit19 (0x00080000): ctrl[0x11] masks stat[0xb] (0x00080000) DMA IRQ on EP1, EP2
     *   EP0 OUT stat[8] (0x00020000) has ctrl[0xe] = 0 (unmasked, ROM idx0 @ 0x105b6ed4). */
    if ((g_usb.ep_stat[0] & 0x00020000u) ||
        ((g_usb.ep_stat[0] & 0x00010000u) && !(g_usb.ep_ctrl[0] & 0x00010000u))) {
        v |= 0x01u;
    }
    if (((g_usb.ep_stat[1] & 0x00010000u) && !(g_usb.ep_ctrl[1] & 0x00010000u)) ||
        ((g_usb.ep_stat[1] & 0x00080000u) && !(g_usb.ep_ctrl[1] & 0x00080000u))) {
        v |= 0x02u;
    }
    if (((g_usb.ep_stat[2] & 0x00010000u) && !(g_usb.ep_ctrl[2] & 0x00010000u)) ||
        ((g_usb.ep_stat[2] & 0x00080000u) && !(g_usb.ep_ctrl[2] & 0x00080000u))) {
        v |= 0x04u;
    }
    if ((g_usb.ep_stat[3] & 0x00010000u) && !(g_usb.ep_ctrl[3] & 0x00010000u)) {
        v |= 0x08u;
    }
    return v;
}

static uint64_t usb_fifo_read(uint8_t *buf, uint16_t len, uint16_t *pos, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        uint8_t b = (*pos < len) ? buf[(*pos)++] : 0;
        v = (v << 8) | b;
    }
    return v;
}

static void usb_fifo_write(uint8_t *buf, uint16_t *len, uint64_t val, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        if (*len < USB_MAX_PKT) {
            buf[(*len)++] = (uint8_t)(val >> (8 * (size - 1 - i)));
        }
    }
}

static uint64_t k10d_usb_read(void *opaque, hwaddr off, unsigned size)
{
    usb_poll_socket();

    /* Endpoint OUT FIFOs (exact 1/2/4-byte big-endian pop) */
    if (off >= 0x1c0 && off < 0x1c4) {
        return usb_fifo_read(g_usb.ep0_out_buf, g_usb.ep0_out_len, &g_usb.ep0_out_pos, size);
    }
    if (off >= 0x1c8 && off < 0x1cc) {
        if (g_usb.dma_out_active) {
            uint32_t aligned = (g_usb.dma_out_len + 3u) & ~3u;
            uint64_t v = 0;
            for (unsigned i = 0; i < size; i++) {
                uint8_t b = 0;
                if (g_usb.dma_out_pos < g_usb.dma_out_len) {
                    if (!g_usb.ep2_out_busy || g_usb.ep2_out_pos >= g_usb.ep2_out_len) {
                        g_usb.ep2_out_busy = 0;
                        g_usb.ep2_out_len = 0;
                        g_usb.ep2_out_pos = 0;
                        usb_deliver_next_ep2();
                        /* Hardware GDMA stalls waiting on USB DREQ until each OUT packet
                         * arrives; wait until data arrives, host disconnects, or BUS_RESET. */
                        while (!g_usb.ep2_out_busy && g_usb.client_fd >= 0 && g_usb.dma_out_active) {
                            struct pollfd pfd = { .fd = g_usb.client_fd, .events = POLLIN };
                            int pr = poll(&pfd, 1, 50);
                            if (pr > 0) {
                                usb_poll_socket();
                                usb_deliver_next_ep2();
                            } else if (pr < 0 && errno != EINTR) {
                                break;
                            }
                        }
                    }
                    if (!g_usb.dma_out_active || !g_usb.ep2_out_busy ||
                        g_usb.ep2_out_pos >= g_usb.ep2_out_len) {
                        fprintf(stderr,
                                "[usb] ERROR: EP2 Bulk-OUT DMA aborted (%u/%u bytes, "
                                "host disconnected or reset)\n",
                                g_usb.dma_out_pos, g_usb.dma_out_len);
                        g_usb.dma_out_active = 0;
                        g_usb.ep2_out_busy = 0;
                        g_usb.ep2_out_len = 0;
                        g_usb.ep2_out_pos = 0;
                        g_usb.ep_stat[2] &= ~0x00010008u;
                        usb_update_irq_bit();
                        return 0;
                    }
                    b = g_usb.ep2_out_buf[g_usb.ep2_out_pos++];
                    g_usb.dma_out_pos++;
                    if (g_usb.ep2_out_pos >= g_usb.ep2_out_len) {
                        g_usb.ep2_out_busy = 0;
                        g_usb.ep2_out_len = 0;
                        g_usb.ep2_out_pos = 0;
                    }
                }
                g_usb.dma_out_read++;
                v = (v << 8) | b;
            }
            if (g_usb.dma_out_read >= aligned && g_usb.dma_out_pos >= g_usb.dma_out_len) {
                g_usb.ep2_out_busy = 0;
                g_usb.ep2_out_len = 0;
                g_usb.ep2_out_pos = 0;
                g_usb.dma_out_active = 0;
                g_usb.ep_stat[2] &= ~0x00010008u;
                g_usb.ep_stat[2] |= 0x00080000u; /* EP2 DMA RX complete IRQ (stat[0xb]) */
                if (g_usb.log_on) {
                    fprintf(stderr, "[usb] DMA recv EP2 BULK_OUT complete len=%u\n",
                            g_usb.dma_out_len);
                }
                usb_update_irq_bit();
            }
            return v;
        }
        return usb_fifo_read(g_usb.ep2_out_buf, g_usb.ep2_out_len, &g_usb.ep2_out_pos, size);
    }

    uint32_t word = 0;
    hwaddr woff = off & ~3ULL;
    switch (woff) {
    case 0x00: word = g_usb.conf; break;
    case 0x04: word = g_usb.mode; break;
    case 0x08: word = g_usb.ints; break;
    case 0x0c: word = g_usb.epinten; break;
    case 0x10: word = usb_compute_epints(); break;
    case 0x14: word = g_usb.dma_ctrl; break;
    case 0x24: word = g_usb.dma_in_len; break;
    case 0x28: word = g_usb.dma_out_len; break;
    case 0x70: word = (uint32_t)(g_usb.ep0_out_len & 0x7fu) | ((uint32_t)(g_usb.ep0_in_len & 0x7fu) << 8); break;
    case 0x78: word = g_usb.ep1_in_len & 0x7ffu; break;
    case 0x80: word = g_usb.ep2_out_len & 0x7ffu; break;
    case 0x88: word = g_usb.ep3_in_len & 0x7ffu; break;
    case 0xf0: word = g_usb.dev_addr; break;
    case 0x100: word = g_usb.ep_ctrl[0]; break;
    case 0x104: word = g_usb.ep_stat[0]; break;
    case 0x108: word = g_usb.ep_ctrl[1]; break;
    case 0x10c: word = g_usb.ep_stat[1]; break;
    case 0x110: word = g_usb.ep_ctrl[2]; break;
    case 0x114: word = g_usb.ep_stat[2]; break;
    case 0x118: word = g_usb.ep_ctrl[3]; break;
    case 0x11c: word = g_usb.ep_stat[3]; break;
    case 0x200: case 0x204: case 0x208: case 0x20c: case 0x210:
        word = g_usb.epbuf[(woff - 0x200) / 4];
        break;
    case 0x400: word = g_usb.dma_in_aligned; break;
    default:
        if (woff < sizeof(g_usb.raw_regs)) {
            word = g_usb.raw_regs[woff / 4];
        }
        break;
    }

    if (size == 4) return word;
    unsigned shift = (4 - size - (off & 3)) * 8;
    return (word >> shift) & ((1ULL << (size * 8)) - 1);
}

static void k10d_usb_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    /* Endpoint IN FIFOs (exact 1/2/4-byte big-endian push matching usb_xfer_buf_read_to_fifo!) */
    if (off >= 0x180 && off < 0x184) {
        usb_fifo_write(g_usb.ep0_in_buf, &g_usb.ep0_in_len, val, size);
        return;
    }
    if (off >= 0x184 && off < 0x188) {
        if (g_usb.dma_in_active) {
            uint16_t mps = (g_usb.mode & 1u) ? 64u : 512u;
            for (unsigned i = 0; i < size; i++) {
                uint8_t b = (uint8_t)(val >> (8 * (size - 1 - i)));
                g_usb.dma_in_written++;
                if (g_usb.dma_in_pos < g_usb.dma_in_len) {
                    if (g_usb.ep1_in_len < USB_MAX_PKT) {
                        g_usb.ep1_in_buf[g_usb.ep1_in_len++] = b;
                    }
                    g_usb.dma_in_pos++;
                    if (g_usb.ep1_in_len >= mps) {
                        usb_send_msg(USB_MSG_BULK_IN, 1, g_usb.ep1_in_buf, g_usb.ep1_in_len);
                        if (g_usb.log_on) {
                            fprintf(stderr, "[usb] DMA sent EP1 BULK_IN len=%u\n", g_usb.ep1_in_len);
                        }
                        g_usb.ep1_in_len = 0;
                    }
                }
            }
            if (g_usb.dma_in_written >= g_usb.dma_in_aligned &&
                g_usb.dma_in_pos >= g_usb.dma_in_len) {
                if (g_usb.ep1_in_len > 0) {
                    usb_send_msg(USB_MSG_BULK_IN, 1, g_usb.ep1_in_buf, g_usb.ep1_in_len);
                    if (g_usb.log_on) {
                        fprintf(stderr, "[usb] DMA sent EP1 BULK_IN tail len=%u\n", g_usb.ep1_in_len);
                    }
                    g_usb.ep1_in_len = 0;
                }
                g_usb.dma_in_active = 0;
                g_usb.ep_stat[1] |= 0x00080000u; /* EP1 DMA TX complete IRQ (stat[0xb]) */
                usb_update_irq_bit();
            }
            return;
        }
        usb_fifo_write(g_usb.ep1_in_buf, &g_usb.ep1_in_len, val, size);
        return;
    }
    if (off >= 0x18c && off < 0x190) {
        usb_fifo_write(g_usb.ep3_in_buf, &g_usb.ep3_in_len, val, size);
        return;
    }

    uint32_t v = (uint32_t)val;
    hwaddr woff = off & ~3ULL;
    switch (woff) {
    case 0x00: /* CONF */
        if (v & 0x08u) {
            /* Soft reset: clear endpoints & auto-clear bit 3 */
            g_usb.ep0_in_len = g_usb.ep1_in_len = g_usb.ep3_in_len = 0;
            g_usb.ep0_out_busy = g_usb.ep2_out_busy = 0;
            g_usb.dma_in_active = g_usb.dma_out_active = 0;
            g_usb.ep_stat[0] = g_usb.ep_stat[1] = g_usb.ep_stat[2] = g_usb.ep_stat[3] = 0;
            g_usb.ints = (g_usb.ints & ~0x18008000u) | 0x20000u; /* HS ready */
            v &= ~0x08u;
        }
        g_usb.conf = v;
        usb_poll_socket();
        if ((g_usb.mode & 0x4020u) == 0 && (v & 0x04u) && g_usb.client_fd >= 0 && !g_usb.connected_sent) {
            uint8_t sp = (g_usb.mode & 1u) ? 1 : 2;
            usb_send_msg(USB_MSG_CONNECT, 0, &sp, 1);
            g_usb.connected_sent = 1;
        }
        break;
    case 0x04: /* MODE */
        g_usb.mode = v;
        g_usb.ints = (g_usb.ints & ~0x30000u) | ((v & 1u) ? 0x10000u : 0x20000u);
        if (v & 0x20u) {
            g_usb.connected_sent = 0; /* soft disconnect allows next connect to announce */
        }
        usb_poll_socket();
        if ((v & 0x4020u) == 0 && (g_usb.conf & 0x04u) && g_usb.client_fd >= 0 && !g_usb.connected_sent) {
            uint8_t sp = (v & 1u) ? 1 : 2;
            usb_send_msg(USB_MSG_CONNECT, 0, &sp, 1);
            g_usb.connected_sent = 1;
        }
        break;
    case 0x08: /* INTS (W0C on bus IRQ status bits 31..24, matching 0x104ab4d4 & 0x104ab748) */
        g_usb.ints = (g_usb.ints & ~0xff000000u) | (g_usb.ints & v & 0xff000000u);
        break;
    case 0x0c: /* EPINTEN */
        g_usb.epinten = v;
        break;
    case 0x14: /* DMACTRL (usb_dma_channel_start_rx @ 0x104ab006, start_tx @ 0x104aaf94) */
        g_usb.dma_ctrl = v;
        if (v & 0x00020000u) {
            /* EP1 Bulk IN DMA armed: collect exact dma_in_len bytes out of dma_in_aligned */
            g_usb.dma_in_active = 1;
            g_usb.dma_in_pos = 0;
            g_usb.dma_in_written = 0;
            g_usb.ep1_in_len = 0;
        } else if (v & 0x02u) {
            g_usb.dma_in_active = 0;
            g_usb.dma_in_pos = 0;
            g_usb.dma_in_written = 0;
        }
        if (v & 0x00040000u) {
            /* EP2 Bulk OUT DMA armed (usb_dma_channel_start_tx @ 0x104aaf94) */
            g_usb.dma_out_active = 1;
            g_usb.dma_out_pos = 0;
            g_usb.dma_out_read = 0;
        } else if (v & 0x04u) {
            g_usb.dma_out_active = 0;
            g_usb.dma_out_pos = 0;
            g_usb.dma_out_read = 0;
            usb_deliver_next_ep2();
        }
        break;
    case 0x24: /* DMA_IN_LEN */
        g_usb.dma_in_len = v;
        break;
    case 0x28: /* DMA_OUT_LEN */
        g_usb.dma_out_len = v;
        break;
    case 0xf0: /* Device address */
        g_usb.dev_addr = v;
        if (g_usb.log_on) {
            fprintf(stderr, "[usb] F0 dev_addr = 0x%08x\n", v);
        }
        break;
    case 0x100: /* EP0_CTRL (ROM idx0/2: b0=IN_RST, b1=OUT_RST, b2=0x04 STALL) */
        if (v & 0x01u) {
            g_usb.ep0_in_len = 0;
        }
        if (v & 0x02u) {
            g_usb.ep0_out_busy = 0;
            g_usb.ep0_out_len = 0;
            g_usb.ep0_out_pos = 0;
            g_usb.ep_stat[0] &= ~0x00020010u;
        }
        g_usb.ep_ctrl[0] = v & ~0x03u;
        if ((v & 0x04u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 0, NULL, 0);
            g_usb.ep_ctrl[0] &= ~0x04u;
        }
        break;
    case 0x104: /* EP0_STAT (ROM idx0/2: W0C set_mask=0x00e70000, OUT rel=0x10, IN commit=0x08) */
        /* W0C on IRQ flags (0x30000) */
        g_usb.ep_stat[0] = (g_usb.ep_stat[0] & ~0x00030000u) | (g_usb.ep_stat[0] & v & 0x00030000u);
        if (v & 0x10u) {
            /* Release EP0 OUT packet buffer (idx0 status_masks[1] = 0x10) */
            g_usb.ep_stat[0] &= ~0x00020010u;
            g_usb.ep0_out_busy = 0;
            g_usb.ep0_out_len = 0;
            g_usb.ep0_out_pos = 0;
            usb_deliver_next_ep0();
        }
        if (v & 0x08u) {
            /* Commit EP0 IN packet to host (idx2 status_masks[1] = 0x08; 0-len sends ZLP) */
            usb_send_msg(USB_MSG_EP0_IN, 0, g_usb.ep0_in_buf, g_usb.ep0_in_len);
            if (g_usb.log_on) {
                fprintf(stderr, "[usb] sent EP0_IN len=%u\n", g_usb.ep0_in_len);
            }
            g_usb.ep0_in_len = 0;
            g_usb.ep_stat[0] &= ~0x08u;
            g_usb.ep_stat[0] |= 0x00010000u; /* TX complete IRQ */
        }
        break;
    case 0x108: /* EP1_CTRL (Bulk IN, ROM idx3: b0=FIFO_RST, b1=0x02 STALL) */
        if (v & 0x01u) {
            g_usb.ep1_in_len = 0;
        }
        g_usb.ep_ctrl[1] = v & ~0x01u;
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 1, NULL, 0);
            g_usb.ep_ctrl[1] &= ~0x02u;
        }
        break;
    case 0x10c: /* EP1_STAT (Bulk IN, ROM idx3: W0C set_mask=0x00ff0000, IN commit=0x04) */
        g_usb.ep_stat[1] = (g_usb.ep_stat[1] & ~0x00090000u) | (g_usb.ep_stat[1] & v & 0x00090000u);
        if (v & 0x04u) {
            usb_send_msg(USB_MSG_BULK_IN, 1, g_usb.ep1_in_buf, g_usb.ep1_in_len);
            if (g_usb.log_on) {
                fprintf(stderr, "[usb] sent EP1 BULK_IN len=%u\n", g_usb.ep1_in_len);
            }
            g_usb.ep1_in_len = 0;
            g_usb.ep_stat[1] &= ~0x04u;
            g_usb.ep_stat[1] |= 0x00010000u;
        }
        break;
    case 0x110: /* EP2_CTRL (Bulk OUT, ROM idx1: b0=FIFO_RST, b1=0x02 STALL) */
        if (v & 0x01u) {
            g_usb.ep2_out_busy = 0;
            g_usb.ep2_out_len = 0;
            g_usb.ep2_out_pos = 0;
            g_usb.ep_stat[2] &= ~0x00010008u;
        }
        g_usb.ep_ctrl[2] = v & ~0x01u;
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 2, NULL, 0);
            g_usb.ep_ctrl[2] &= ~0x02u;
        }
        break;
    case 0x114: /* EP2_STAT (Bulk OUT, ROM idx1: W0C set_mask=0x00ff6000, OUT rel=0x08) */
        g_usb.ep_stat[2] = (g_usb.ep_stat[2] & ~0x00094000u) | (g_usb.ep_stat[2] & v & 0x00094000u);
        if (v & 0x08u) {
            /* [U2 strict] bit16 (0x10000) is a W0C status bit (handled by the line above:
             * cleared only when written 0). Clearing it here as a side-effect of bit3 (OUT
             * release) is the forgiveness: it masks firmware that releases OUT without W0C-ing
             * bit16 (writes bit16=1 -> stays set on silicon -> EP2 Bulk-OUT wedges). Under
             * FRN_STRICT_SILICON, clear ONLY bit3 and leave bit16 stuck if unacked. */
            const int u2_strict = 1;   /* UNCONDITIONAL (d361): the EP2 bit16-stuck wedge is proven
                                        * silicon behaviour; FRN_FORGIVING opt-out retired. */
            if (u2_strict && (g_usb.ep_stat[2] & 0x00010000u) && (v & 0x00010000u)) {
                static int u2 = 0;
                if (!u2++) fprintf(stderr,
                    "[STRICT U2] EP2_STAT bit3 release would clear bit16 the firmware left set "
                    "(W0C bit16 not acked) -> EP2 Bulk-OUT wedges on silicon\n");
                g_usb.ep_stat[2] &= ~0x00000008u;   /* clear only bit3; bit16 stays stuck */
            } else {
                g_usb.ep_stat[2] &= ~0x00010008u;   /* default (forgiving): clears bit16 too */
            }
            g_usb.ep2_out_busy = 0;
            g_usb.ep2_out_len = 0;
            g_usb.ep2_out_pos = 0;
            usb_deliver_next_ep2();
        }
        break;
    case 0x118: /* EP3_CTRL (Int IN, ROM idx4: b0=FIFO_RST, b1=0x02 STALL) */
        if (v & 0x01u) {
            g_usb.ep3_in_len = 0;
        }
        g_usb.ep_ctrl[3] = v & ~0x01u;
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 3, NULL, 0);
            g_usb.ep_ctrl[3] &= ~0x02u;
        }
        break;
    case 0x11c: /* EP3_STAT (Int IN, ROM idx4: W0C set_mask=0x00ff0000, IN commit=0x04) */
        g_usb.ep_stat[3] = (g_usb.ep_stat[3] & ~0x00010000u) | (g_usb.ep_stat[3] & v & 0x00010000u);
        if (v & 0x04u) {
            usb_send_msg(USB_MSG_INT_IN, 3, g_usb.ep3_in_buf, g_usb.ep3_in_len);
            g_usb.ep3_in_len = 0;
            g_usb.ep_stat[3] &= ~0x04u;
            g_usb.ep_stat[3] |= 0x00010000u;
        }
        break;
    case 0x200: case 0x204: case 0x208: case 0x20c: case 0x210:
        g_usb.epbuf[(woff - 0x200) / 4] = v;
        break;
    case 0x400: /* DMA_IN_ALIGNED */
        g_usb.dma_in_aligned = v;
        break;
    default:
        if (woff < sizeof(g_usb.raw_regs)) {
            g_usb.raw_regs[woff / 4] = v;
        }
        break;
    }
    usb_poll_socket();
    usb_update_irq_bit();
}

static const MemoryRegionOps k10d_usb_ops = {
    .read = k10d_usb_read,
    .write = k10d_usb_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static int usb_open_listen_sock(const char *path)
{
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        fprintf(stderr, "[usb] socket() failed: %s\n", strerror(errno));
        return -1;
    }
    struct sockaddr_un sa;
    memset(&sa, 0, sizeof(sa));
    sa.sun_family = AF_UNIX;
    snprintf(sa.sun_path, sizeof(sa.sun_path), "%s", path);
    unlink(sa.sun_path);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(fd, 2) < 0) {
        fprintf(stderr, "[usb] bind/listen %s failed: %s\n", path, strerror(errno));
        close(fd);
        return -1;
    }
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    g_usb.listen_fd = fd;
    snprintf(g_usb.sock_path, sizeof(g_usb.sock_path), "%s", path);
    atexit(usb_cleanup_sock);
    return 0;
}

int k10d_usb_init(MemoryRegion *sysmem)
{
    const char *path = getenv("FRN_USB_SOCK");
    if (!path || !*path) {
        return 0;
    }
    memset(&g_usb, 0, sizeof(g_usb));
    g_usb.listen_fd = -1;
    g_usb.client_fd = -1;
    g_usb.log_on = getenv("FRN_USB_LOG") ? 1 : 0;
    g_usb.mode = 0xff004020u; /* disconnected, phy_pd, bus IRQs masked */
    g_usb.epinten = 0x0fu;
    g_usb.ints = 0x20000u;    /* HS capable, not busy */
    g_usb.ep_ctrl[0] = 0x00e70000u;
    g_usb.ep_ctrl[1] = 0x00ff0000u;
    g_usb.ep_ctrl[2] = 0x00ff6000u;
    g_usb.ep_ctrl[3] = 0x00f70000u;

    if (usb_open_listen_sock(path) < 0) {
        return 0;
    }

    MemoryRegion *mr = g_new(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &k10d_usb_ops, NULL, "k10d.usb-hdc", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0x68000000, mr, 1);
    k10d_usb_active = 1;
    usb_tick_div = 0;
    usb_update_irq_bit();
    fprintf(stderr, "[usb] MB86S02 USB 2.0 HDC listening on %s (0x68000000)\n", path);
    return 1;
}

/*
 * Periodic host-socket poll so interrupt-driven firmware (stock usb_hdc_ctrl_on_irq
 * @ 0x104ab5b2 sleeping in wai_flg) receives BUS_RESET / SETUP / BULK_OUT packets
 * and wakes via Vector 48 without polling 0x68000008.
 */
void k10d_usb_tick(void)
{
    if (!k10d_usb_active) {
        return;
    }
    /* Count down TRSTRCY reset recovery only after firmware has acked INTS[28]
     * (BUS_RESET), so both ISR-driven stock (UsbDeviceTask post-reset) and
     * polled firmware (usb_reset_endpoints right after INTS ack) finish EP0
     * resets before SETUP is delivered. */
    if (g_usb.reset_hold_ticks > 0u && (g_usb.ints & 0x10000000u) == 0u) {
        if (--g_usb.reset_hold_ticks == 0u) {
            usb_deliver_next_ep0();
        }
    }
    if ((++usb_tick_div & 0x0fffu) == 0u) {
        usb_poll_socket();
    }
}

/*
 * Level-triggered MB86S02 external interrupt output -> FR30 Vector 48 (ICR32 @
 * 0x460, irq_idx 0x1d). Stock polarity (usb_hdc_ctrl_enable_irqs @ 0x104ab4d4,
 * usb_hdc_ctrl_apply_speed_and_unmask @ 0x104ab900):
 *   - CONF bit 2 (0x00000004): global HDC INT pin enable (1 = enabled)
 *   - MODE[31:24]: bus IRQ mask (1 = masked, 0 = unmasked; bit28=BUS_RESET, bit27=SETUP)
 *   - EPINTEN[3:0]: EP0..3 IRQ mask (1 = masked, 0 = unmasked)
 */
int k10d_usb_irq48(void)
{
    if (!k10d_usb_active) {
        return 0;
    }
    if ((g_usb.conf & 0x00000004u) == 0u) {
        return 0;
    }
    uint32_t bus_pend = (g_usb.ints & 0xff000000u) & ~(g_usb.mode & 0xff000000u);
    uint32_t ep_pend  = usb_compute_epints() & (~g_usb.epinten & 0x0fu);
    return (bus_pend != 0u || ep_pend != 0u) ? 1 : 0;
}

/* ---- K100D compact MB86S02-family USB 2.0 HDC at 0x73000000 ---- */

static uint32_t k100d_usb_compute_epints(void)
{
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) {
        if (((g_usb.ep_stat[i] >> 8) & ~g_usb.ep_ctrl[i] & 0x0f00u) != 0u) {
            v |= (1u << i);
        }
    }
    return v;
}

static uint64_t k100d_usb_read(void *opaque, hwaddr off, unsigned size)
{
    usb_poll_socket();

    /* Endpoint OUT FIFOs: +0xc0 EP0 OUT, +0xc4 EP1 Bulk OUT */
    if (off >= 0xc0 && off < 0xc4) {
        return usb_fifo_read(g_usb.ep0_out_buf, g_usb.ep0_out_len, &g_usb.ep0_out_pos, size);
    }
    if (off >= 0xc4 && off < 0xc8) {
        return usb_fifo_read(g_usb.ep2_out_buf, g_usb.ep2_out_len, &g_usb.ep2_out_pos, size);
    }

    uint32_t word = 0;
    hwaddr woff = off & ~3ULL;
    switch (woff) {
    case 0x00: word = g_usb.conf; break;
    case 0x04: word = (g_usb.mode & 0x0000ffffu) | (g_usb.ints & 0xffff0000u); break;
    case 0x08: word = (g_usb.epinten & 0x0000ffffu) | (k100d_usb_compute_epints() << 16); break;
    case 0x0c: word = g_usb.dma_ctrl; break;
    case 0x18: word = g_usb.dma_ep_sel; break;
    case 0x1c: word = (g_usb.dma_ep_sel == 1u) ? g_usb.dma_out_len : g_usb.dma_in_len; break;
    case 0x20:
        word = (uint32_t)(g_usb.ep0_out_len & 0x7fu) |
               ((uint32_t)(g_usb.ep2_out_len & 0x7ffu) << 16);
        break;
    case 0x40: /* EP0 combined ctrl/stat: IN_RDY bit 3 (0x08) always 1, OUT_RDY bit 4 (0x10) */
        word = (g_usb.ep_ctrl[0] & 0x0000ff27u) | (g_usb.ep_stat[0] & 0x00ff0010u) | 0x08u;
        break;
    case 0x44: /* EP1 Bulk OUT combined ctrl/stat: OUT_RDY bit 3 (0x08) */
        word = (g_usb.ep_ctrl[1] & 0x0000ff03u) | (g_usb.ep_stat[1] & 0x00ff0008u);
        break;
    case 0x48: /* EP2 Bulk IN combined ctrl/stat: IN_RDY bit 2 (0x04) always 1 */
        word = (g_usb.ep_ctrl[2] & 0x0000ff03u) | (g_usb.ep_stat[2] & 0x00ff0000u) | 0x04u;
        break;
    case 0x4c: /* EP3 Int IN combined ctrl/stat: IN_RDY bit 2 (0x04) always 1 */
        word = (g_usb.ep_ctrl[3] & 0x0000ff03u) | (g_usb.ep_stat[3] & 0x00ff0000u) | 0x04u;
        break;
    case 0x100: case 0x104: case 0x108: case 0x10c: case 0x110:
        word = g_usb.epbuf[(woff - 0x100) / 4];
        break;
    case 0x200: word = g_usb.dma_in_aligned; break;
    default:
        if (woff < sizeof(g_usb.raw_regs)) word = g_usb.raw_regs[woff / 4];
        break;
    }
    if (size == 4) return word;
    unsigned shift = (4 - size - (off & 3)) * 8;
    return (word >> shift) & ((1ULL << (size * 8)) - 1);
}

static void k100d_usb_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    /* Endpoint IN FIFOs: +0x80 EP0 IN, +0x88 EP2 Bulk IN, +0x8c EP3 Int IN */
    if (off >= 0x80 && off < 0x84) {
        usb_fifo_write(g_usb.ep0_in_buf, &g_usb.ep0_in_len, val, size);
        return;
    }
    if (off >= 0x88 && off < 0x8c) {
        if (g_usb.dma_in_active) {
            uint16_t mps = (g_usb.mode & 1u) ? 64u : 512u;
            for (unsigned i = 0; i < size; i++) {
                uint8_t b = (uint8_t)(val >> (8 * (size - 1 - i)));
                g_usb.dma_in_written++;
                if (g_usb.dma_in_pos < g_usb.dma_in_len) {
                    if (g_usb.ep1_in_len < USB_MAX_PKT) {
                        g_usb.ep1_in_buf[g_usb.ep1_in_len++] = b;
                    }
                    g_usb.dma_in_pos++;
                    if (g_usb.ep1_in_len >= mps) {
                        usb_send_msg(USB_MSG_BULK_IN, 2, g_usb.ep1_in_buf, g_usb.ep1_in_len);
                        if (g_usb.log_on) {
                            fprintf(stderr, "[k100d-usb] DMA sent EP2 BULK_IN len=%u\n", g_usb.ep1_in_len);
                        }
                        g_usb.ep1_in_len = 0;
                    }
                }
            }
            if (g_usb.dma_in_written >= g_usb.dma_in_aligned &&
                g_usb.dma_in_pos >= g_usb.dma_in_len) {
                if (g_usb.ep1_in_len > 0) {
                    usb_send_msg(USB_MSG_BULK_IN, 2, g_usb.ep1_in_buf, g_usb.ep1_in_len);
                    if (g_usb.log_on) {
                        fprintf(stderr, "[k100d-usb] DMA sent EP2 BULK_IN tail len=%u\n", g_usb.ep1_in_len);
                    }
                    g_usb.ep1_in_len = 0;
                }
                g_usb.dma_in_active = 0;
                g_usb.ep_stat[2] |= 0x00080000u; /* EP2 DMA TX complete IRQ */
            }
            return;
        }
        usb_fifo_write(g_usb.ep1_in_buf, &g_usb.ep1_in_len, val, size);
        return;
    }
    if (off >= 0x8c && off < 0x90) {
        usb_fifo_write(g_usb.ep3_in_buf, &g_usb.ep3_in_len, val, size);
        return;
    }

    uint32_t v = (uint32_t)val;
    hwaddr woff = off & ~3ULL;
    switch (woff) {
    case 0x00: /* CONF */
        if (v & 0x08u) {
            g_usb.ep0_in_len = g_usb.ep1_in_len = g_usb.ep3_in_len = 0;
            g_usb.ep0_out_busy = g_usb.ep2_out_busy = 0;
            g_usb.ep0_q_head = g_usb.ep0_q_tail = 0;
            g_usb.ep2_q_head = g_usb.ep2_q_tail = 0;
            g_usb.dma_in_active = g_usb.dma_out_active = 0;
            g_usb.ep_stat[0] = g_usb.ep_stat[1] = g_usb.ep_stat[2] = g_usb.ep_stat[3] = 0;
            g_usb.ints &= ~0x3f038000u;
            v &= ~0x08u;
        }
        g_usb.conf = v;
        break;
    case 0x04: /* MODE (low 16b) + INTS (W0C bits 29:24) */
        g_usb.mode = v & 0x0000ffffu;
        g_usb.ints = (g_usb.ints & ~0x3f000000u) | (g_usb.ints & v & 0x3f000000u);
        if (v & 0x0020u) {
            g_usb.connected_sent = 0;
        }
        usb_poll_socket();
        if ((g_usb.mode & 0x0020u) == 0u && g_usb.client_fd >= 0 && !g_usb.connected_sent) {
            uint8_t sp = (g_usb.mode & 1u) ? 1 : 2;
            usb_send_msg(USB_MSG_CONNECT, 0, &sp, 1);
            g_usb.connected_sent = 1;
            if (g_usb.log_on) {
                fprintf(stderr, "[k100d-usb] sent CONNECT speed=%u\n", sp);
            }
            /* USB 2.0 hosts wait out connect debounce (TATTDB >= 100 ms) before driving
             * BUS_RESET; defer polling to the next periodic tick (~1024 insns = ~30 us)
             * rather than delivering a host reset inside the same pull-up write. */
            return;
        }
        break;
    case 0x08: /* EPINTEN (low 16b) */
        g_usb.epinten = v & 0x0000ffffu;
        break;
    case 0x0c: /* DMACTRL: b17=EP1 OUT DMA, b18=EP2 IN DMA, b1/b2=reset */
        g_usb.dma_ctrl = v;
        if (v & 0x00040000u) {
            g_usb.dma_in_active = 1;
            g_usb.dma_in_pos = 0;
            g_usb.dma_in_written = 0;
            g_usb.ep1_in_len = 0;
            if (g_usb.dma_in_aligned < g_usb.dma_in_len) {
                g_usb.dma_in_aligned = (g_usb.dma_in_len + 3u) & ~3u;
            }
        } else if (v & 0x00020000u) {
            /* EP1 Bulk OUT DMA armed once FR60 DMAC ch2 writes DMADA2 and sets DE (k100d_usb_dma_out_arm) */
            g_usb.dma_out_pos = 0;
        } else if (v & 0x06u) {
            g_usb.dma_in_active = 0;
            g_usb.dma_out_active = 0;
        }
        break;
    case 0x18: /* DMA EP select */
        g_usb.dma_ep_sel = v & 0x0fu;
        break;
    case 0x1c: /* DMA byte length */
        if (g_usb.dma_ep_sel == 1u) g_usb.dma_out_len = v;
        else g_usb.dma_in_len = v;
        break;
    case 0x40: /* EP0 combined ctrl/stat */
        g_usb.ep_stat[0] = (g_usb.ep_stat[0] & ~0x000f0000u) | (g_usb.ep_stat[0] & v & 0x000f0000u);
        g_usb.ep_ctrl[0] = (v & 0x0000ff24u);
        if (v & 0x01u) g_usb.ep0_in_len = 0;
        if (v & 0x02u) {
            g_usb.ep0_out_busy = 0;
            g_usb.ep0_out_len = 0;
            g_usb.ep0_out_pos = 0;
            g_usb.ep_stat[0] &= ~0x00020010u;
        }
        if ((v & 0x04u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 0, NULL, 0);
            g_usb.ep_ctrl[0] &= ~0x04u;
        }
        if (v & 0x10u) {
            g_usb.ep_stat[0] &= ~0x10u;
            g_usb.ep0_out_busy = 0;
            g_usb.ep0_out_len = 0;
            g_usb.ep0_out_pos = 0;
            usb_deliver_next_ep0();
        }
        if (v & 0x08u) {
            usb_send_msg(USB_MSG_EP0_IN, 0, g_usb.ep0_in_buf, g_usb.ep0_in_len);
            if (g_usb.log_on) {
                fprintf(stderr, "[k100d-usb] sent EP0_IN len=%u\n", g_usb.ep0_in_len);
            }
            g_usb.ep0_in_len = 0;
            g_usb.ep_stat[0] |= 0x00010000u; /* EP0 IN TX done IRQ */
            /* A real USB 2.0 host must complete the status stage before issuing the next
             * SETUP; defer polling to the next periodic tick (~1024 insns = ~30 us) rather
             * than delivering a follow-up packet inside the same EP0_IN commit write. */
            return;
        }
        break;
    case 0x44: /* EP1 Bulk OUT combined ctrl/stat */
        g_usb.ep_stat[1] = (g_usb.ep_stat[1] & ~0x000f0000u) | (g_usb.ep_stat[1] & v & 0x000f0000u);
        g_usb.ep_ctrl[1] = (v & 0x0000ff02u);
        if (v & 0x01u) {
            g_usb.ep2_out_busy = 0;
            g_usb.ep2_out_len = 0;
            g_usb.ep2_out_pos = 0;
            g_usb.ep_stat[1] &= ~0x00010008u;
        }
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 1, NULL, 0);
            g_usb.ep_ctrl[1] &= ~0x02u;
        }
        if (v & 0x08u) {
            g_usb.ep_stat[1] &= ~0x08u;
            g_usb.ep2_out_busy = 0;
            g_usb.ep2_out_len = 0;
            g_usb.ep2_out_pos = 0;
            usb_deliver_next_ep2();
        }
        break;
    case 0x48: /* EP2 Bulk IN combined ctrl/stat */
        g_usb.ep_stat[2] = (g_usb.ep_stat[2] & ~0x000f0000u) | (g_usb.ep_stat[2] & v & 0x000f0000u);
        g_usb.ep_ctrl[2] = (v & 0x0000ff02u);
        if (v & 0x01u) g_usb.ep1_in_len = 0;
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 2, NULL, 0);
            g_usb.ep_ctrl[2] &= ~0x02u;
        }
        if (v & 0x04u) {
            usb_send_msg(USB_MSG_BULK_IN, 2, g_usb.ep1_in_buf, g_usb.ep1_in_len);
            if (g_usb.log_on) {
                fprintf(stderr, "[k100d-usb] sent EP2 BULK_IN len=%u\n", g_usb.ep1_in_len);
            }
            g_usb.ep1_in_len = 0;
            g_usb.ep_stat[2] |= 0x00010000u; /* EP2 IN TX done IRQ */
        }
        break;
    case 0x4c: /* EP3 Int IN combined ctrl/stat */
        g_usb.ep_stat[3] = (g_usb.ep_stat[3] & ~0x000f0000u) | (g_usb.ep_stat[3] & v & 0x000f0000u);
        g_usb.ep_ctrl[3] = (v & 0x0000ff02u);
        if (v & 0x01u) g_usb.ep3_in_len = 0;
        if ((v & 0x02u) && g_usb.connected_sent) {
            usb_send_msg(USB_MSG_STALL, 3, NULL, 0);
            g_usb.ep_ctrl[3] &= ~0x02u;
        }
        if (v & 0x04u) {
            usb_send_msg(USB_MSG_INT_IN, 3, g_usb.ep3_in_buf, g_usb.ep3_in_len);
            g_usb.ep3_in_len = 0;
            g_usb.ep_stat[3] |= 0x00010000u;
        }
        break;
    case 0x100: case 0x104: case 0x108: case 0x10c: case 0x110:
        g_usb.epbuf[(woff - 0x100) / 4] = v;
        break;
    case 0x200:
        g_usb.dma_in_aligned = (v + 3u) & ~3u;
        break;
    default:
        if (woff < sizeof(g_usb.raw_regs)) g_usb.raw_regs[woff / 4] = v;
        break;
    }
    usb_poll_socket();
}

static const MemoryRegionOps k100d_usb_ops = {
    .read = k100d_usb_read,
    .write = k100d_usb_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

int k100d_usb_init(MemoryRegion *sysmem, uint8_t *sdram, uint32_t sdram_size)
{
    const char *path = getenv("FRN_USB_SOCK");
    if (!path || !*path) {
        return 0;
    }
    memset(&g_usb, 0, sizeof(g_usb));
    g_usb.k100d_mode = 1;
    g_usb.k100d_sdram = sdram;
    g_usb.k100d_sdram_size = sdram_size;
    g_usb.listen_fd = -1;
    g_usb.client_fd = -1;
    g_usb.log_on = getenv("FRN_USB_LOG") ? 1 : 0;
    g_usb.mode = 0x3f20u;     /* soft_disconn=1, all bus IRQs masked */
    g_usb.epinten = 0xffffu;  /* all EP IRQs masked */
    g_usb.ep_ctrl[0] = 0x0f00u;
    g_usb.ep_ctrl[1] = 0x0f00u;
    g_usb.ep_ctrl[2] = 0x0f00u;
    g_usb.ep_ctrl[3] = 0x0f00u;

    if (usb_open_listen_sock(path) < 0) {
        return 0;
    }

    MemoryRegion *mr = g_new(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &k100d_usb_ops, NULL, "k100d.usb-hdc", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0x73000000, mr, 1);
    k10d_usb_active = 1;
    usb_tick_div = 0;
    fprintf(stderr, "[k100d-usb] USB 2.0 HDC listening on %s (0x73000000)\n", path);
    return 1;
}

void k100d_usb_tick(void)
{
    if (!k10d_usb_active || !g_usb.k100d_mode) {
        return;
    }
    if (g_usb.reset_hold_ticks > 0u && (g_usb.ints & 0x08000000u) == 0u) {
        if (--g_usb.reset_hold_ticks == 0u) {
            usb_deliver_next_ep0();
        }
    }
    if ((++usb_tick_div & 0x03ffu) == 0u) {
        usb_poll_socket();
        k100d_usb_dma_out_drain();
    }
}

int k100d_usb_connected(void)
{
    if (!k10d_usb_active || !g_usb.k100d_mode) {
        return 0;
    }
    usb_poll_socket();
    return g_usb.client_fd >= 0 ? 1 : 0;
}

void k100d_usb_dma_out_arm(uint32_t dst_addr)
{
    if (!k10d_usb_active || !g_usb.k100d_mode) {
        return;
    }
    g_usb.dma_out_dst = dst_addr;
    g_usb.dma_out_pos = 0;
    g_usb.dma_out_active = 1;
    k100d_usb_dma_out_drain();
}

int k100d_usb_irq(void)
{
    if (!k10d_usb_active || !g_usb.k100d_mode) {
        return 0;
    }
    uint32_t bus_pend = ((g_usb.ints & 0x3f000000u) >> 16) & (~g_usb.mode & 0x3f00u);
    uint32_t ep_pend  = k100d_usb_compute_epints() & (~g_usb.epinten & 0x0fu);
    return (bus_pend != 0u || ep_pend != 0u) ? 1 : 0;
}
