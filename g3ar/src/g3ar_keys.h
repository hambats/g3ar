/* g3ar keys: the goggles' 5D joystick and Back button as "key" commands; grabbed only while the menu is open */
#pragma once

void keys_init(void);
void keys_poll(double t, void (*cmd)(double t, const char *m)); /* rescans, reads events, emits key commands */
void keys_grab(int on);                                         /* 1 when the menu opens, 0 when it closes */
void keys_close(void);
