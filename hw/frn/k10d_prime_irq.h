#ifndef HW_FRN_K10D_PRIME_IRQ_H
#define HW_FRN_K10D_PRIME_IRQ_H

/*
 * Pentax K10D PRIME ASIC & CSIO level-triggered interrupt queries (hw/frn/k10d.c):
 *
 * - k10d_prime_irq43(): Vector 43 (irq_idx 0x1b, ICR27 0x45b)
 *     Stock: aeev_hw_irq_source_demux @ 0x104f94a0 case 0x1b ->
 *            asic_irq_handle_rtc @ 0x104faea6 ->
 *            0x401c0104/0124 (2-bit W1C status) & 0x401c0106/0126 (2-bit mask).
 *
 * - k10d_prime_irq50(): Vector 50 (irq_idx 0x1f, ICR34 0x462)
 *     Stock: aeev_hw_irq_source_demux @ 0x104f94a0 case 0x1f ->
 *            asic_irq_handle_4004 @ 0x104fafea (0x400403f4 mask & 0x400403f6 W1C, & 0xb802)
 *            asic_irq_handle_4005 @ 0x104faf98 (0x40050008 mask & 0x4005000a W1C, & 0x8800)
 *            asic_irq_handle_4007 @ 0x104faf48 (0x4007000c b15 enable & b7 W1C status).
 *
 * - k10d_csio_irq53(): Vector 53 (irq_idx 0x22, ICR37 0x465)
 *     Stock: imaging_irq_mux50_isr @ 0x1043e8b8 ->
 *            (~*(0x6b00000c) & *(0x6b00002c)) bits 24..26 gated with
 *            CSIO ch0..2 control regs (0x5c004000/20/40 & 0x1800 == 0x1800).
 */
int k10d_prime_irq43(void);
int k10d_prime_irq50(void);
int k10d_csio_irq53(void);

#endif /* HW_FRN_K10D_PRIME_IRQ_H */
