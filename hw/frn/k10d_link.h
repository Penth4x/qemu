#ifndef HW_FRN_K10D_LINK_H
#define HW_FRN_K10D_LINK_H
/* hw/frn/k10d_link.c: the main CPU's companion / DSP serial link (CSIO 0x5c004040/43, handshake 0x50000106) */
bool k10d_link_read8(CPUFRNState *e, uint32_t a, uint32_t *v);
bool k10d_link_read16(CPUFRNState *e, uint32_t a, uint32_t *v);
void k10d_link_write8(CPUFRNState *e, uint32_t a, uint32_t v);
void k10d_link_write16(CPUFRNState *e, uint32_t a, uint32_t v);
#endif
