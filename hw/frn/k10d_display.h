/* K10D rear display + buttons (interactive) — see k10d_display.c. */
#ifndef HW_FRN_K10D_DISPLAY_H
#define HW_FRN_K10D_DISPLAY_H
void k10d_display_init(void);
int k10d_frames_tick(long ic, uint64_t *hash_out);   /* FRN_FRAMES: guest-time screen capture */
int k10d_frames_final(long ic, uint64_t *hash_out);  /* FRN_FRAMES: the screen at exit, stable or not */
#endif
bool k10d_key_inject(const char *name, bool down);   /* FRN_INPUT: qcode name ("down", "ret", "m") */
