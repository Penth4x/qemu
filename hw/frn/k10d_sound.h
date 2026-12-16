#ifndef HW_FRN_K10D_SOUND_H
#define HW_FRN_K10D_SOUND_H

enum { K10D_SND_RELEASE, K10D_SND_CLOSE, K10D_SND_MOTOR, K10D_SND_BEEP };

void k10d_sound_init(void);
/* hz and len_ms: the beep's pitch and length, the motor's run time; 0 = the default */
void k10d_sound_event(int ev, int hz, int len_ms);

#endif
