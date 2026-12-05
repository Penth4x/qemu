/* K10D rear display + buttons (interactive) — see k10d_display.c. */
#ifndef HW_FRN_K10D_DISPLAY_H
#define HW_FRN_K10D_DISPLAY_H
void k10d_display_init(void);
#endif
bool k10d_key_inject(const char *name, bool down);   /* FRN_INPUT: qcode name ("down", "ret", "m") */
