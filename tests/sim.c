// Same controller, synthetic nonlinear surface. Commands prefixed ! are test fixtures only.
#include "control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int d[6], steps, force = -1, fail_io, blocked;
static int energized, analog_calls;
static uint32_t ms;
bool hw_adc_init(unsigned r) { analog_calls++; return r == 1; }
bool hw_read(int *v) {
    analog_calls++;
    if (fail_io == 1)
        return false;
    float surface = 30 + 3 * sin((d[1] - 32768) * 0.02) + 2 * cos((d[2] - 32768) * 0.03);
    *v = force >= 0
             ? force
             : 32768 - (int)fmin(32768, d[5] * 2.4 * exp((d[3] - 32768 + steps * 5 - surface) / 8));
    return true;
}
bool hw_init(int park) {
    analog_calls++;
    d[1] = d[2] = 32768;
    d[3] = park;
    d[5] = 0;
    return true;
}
bool hw_write(int ch, int code) {
    analog_calls++;
    d[ch] = code;
    return fail_io != 2;
}
bool hw_send(const char *s, int len) {
    if (blocked)
        return false;
    fwrite(s, 1, len, stdout);
    return true;
}
bool motor_prepare(int type, const int *pins) {
    (void)type;
    (void)pins;
    return true;
}
void motor_step(int dir) { steps += dir; energized = 1; }
void motor_off(void) { energized = 0; }
int main(void) {
    char line[512];
    hw_init(32768);
    analog_calls = 0;
    while (fgets(line, sizeof(line), stdin)) {
        if (line[0] == '!') {
            int arg = atoi(line + 2);
            switch (line[1]) {
            case 'm':
                printf("MOTOR=%d,%d\n", energized, analog_calls);
                break;
            case 'g':
                ms += arg;
                break;
            case 't':
                for (int i = 0; i < arg; i++)
                    control_tick(++ms);
                break;
            case 'r':
                force = arg;
                break;
            case 'e':
                fail_io = arg;
                break;
            case 'b':
                blocked = arg;
                break;
            case 'd':
                control_disconnect();
                break;
            case 'p':
                printf("OUTPUT=%d,%d,%d,%d,%d\n", d[1], d[2], d[3], d[5], steps);
                break;
            }
        } else
            for (char *p = line; *p; p++)
                control_input(*p);
        for (int i = 0; i < 65; i++)
            control_tick(ms);
        fflush(stdout);
    }
}
