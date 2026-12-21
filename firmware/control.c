/* STM-H723 control loop. All state changes occur on the foreground thread.
 * One sample per millisecond, independently of CDC transmit availability. */
#include "control.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum State { LOCKED, MONITOR, READY, APPROACH, COARSE, HOLD, SCAN, SWEEP, FAULT, ULNTEST, ULNRUN };
static const char *names[] = {"LOCKED", "MONITOR", "READY", "APPROACH", "COARSE",
                              "HOLD",   "SCAN",    "SWEEP", "FAULT", "ULNTEST", "ULNRUN"};
static uint32_t last_hold;
static bool fast_monitor;
static unsigned block_count;
static uint32_t block_start;
static char block[41];
static enum State state;
enum {
    RANGE,
    ZERO,
    RK,
    TARGET,
    TRIP,
    BIAS,
    BIASMAX,
    PARK,
    END,
    XYLIMIT,
    ELECTRODE,
    ZSTEP,
    KP,
    KI,
    ALPHA,
    INTERVAL,
    DRIVER,
    P1,
    P2,
    P3,
    P4,
    DIR,
    STEPS,
    PERIOD,
    COUNT
};
static int c[COUNT];
static const float span[] = {0, 20480, 12288, 10240, 5120}; // mV
static uint32_t now, last_sample, heartbeat, report, entered, at_position, step_at, unstable;
static int x, y, z, bias, raw, pa, smooth, total_steps, remaining, step_dir;
static bool armed, configured, valid_filter, auto_step, write_failed;
static float filtered, integral, origin;
static int xb, xe, yb, ye, inc, dwell, cc, fields, ix, iy, nx, ny;
static int curve_ch, curve_stop, curve_step, curve_delay;
static char input[320];
static unsigned used;
static bool discard;
static char queue[64][65];
static unsigned head, tail;
static int mode_sign(void) { return c[END] > c[PARK] ? 1 : -1; }
static bool between(int v, int a, int b) { return (v >= a && v <= b) || (v >= b && v <= a); }
static int to_bias(int mv) { return (mv * 4096 + 2500) / 5000; }
static int to_pa(int code) {
    return (int)lroundf((code - c[ZERO]) * span[c[RANGE]] * (1000000.0f / 65536) / c[RK]);
}
static void stop(const char *reason);
static void emit(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(queue[head % 64], 65, fmt, ap);
    va_end(ap);
    if (n < 0 || n > 64 || head - tail >= 63) {
        head = tail = 0;
        stop("USB_OVERFLOW");
        return;
    }
    head++;
}
static void change(enum State s) {
    state = s;
    entered = now;
    unstable = now;
    emit("STATE=%s\r\n", names[s]);
}
static void stop(const char *reason) {
    motor_off();
    if (armed) {
        // Try every independent output even on failure. No physical position sensor.
        bool ok = hw_write(3, c[PARK]);
        ok &= hw_write(5, 0);
        ok &= hw_write(1, 32768);
        ok &= hw_write(2, 32768);
        if (!ok)
            write_failed = true;
    }
    configured = armed = valid_filter = false;
    fields = 0;
    if (write_failed)
        reason = "PARK_UNCONFIRMED_RESET";
    state = reason ? FAULT : LOCKED;
    if (reason)
        emit("FAULT=%s\r\n", reason);
    else
        emit("STATE=LOCKED\r\n");
}
void control_disconnect(void) {
    used = 0;
    discard = false;
    head = tail = 0;
    stop(NULL);
}
static bool move(int ch, int value) {
    if (!hw_write(ch, value)) {
        stop("DAC");
        return false;
    }
    if (ch == 1)
        x = value;
    if (ch == 2)
        y = value;
    if (ch == 3)
        z = value;
    if (ch == 5)
        bias = value;
    return true;
}
static bool measure(void) {
    if (!hw_read(&raw)) {
        stop("ADC_FRAME");
        return false;
    }
    pa = to_pa(raw);
    if (armed && (raw <= 1 || raw >= 65534 || abs(pa) >= c[TRIP])) {
        emit("TRIP=%d,%d\r\n", raw, pa);
        stop("OVERCURRENT_OR_RAIL");
        return false;
    }
    if (!valid_filter)
        filtered = pa;
    else
        filtered += (pa - filtered) * (c[ALPHA] / 1000.f);
    valid_filter = true;
    smooth = (int)lroundf(filtered);
    return true;
}
static bool settings_ok(void) {
    if (c[RANGE] < 1 || c[RANGE] > 4 || abs(c[ZERO] - 32768) > 4096 || abs(c[RK]) < 1000 ||
        abs(c[RK]) > 1000000 || c[TARGET] < 1 || c[TARGET] >= c[TRIP] || c[TRIP] > 1000000 ||
        c[BIAS] < 0 || c[BIAS] > c[BIASMAX] || c[BIASMAX] < 1 || c[BIASMAX] > 4999 ||
        c[PARK] == c[END] || c[ELECTRODE] < 1 || c[ELECTRODE] > 32767 || c[XYLIMIT] < 0 ||
        c[XYLIMIT] > 32767 || abs(c[PARK] - 32768) + c[XYLIMIT] > c[ELECTRODE] ||
        abs(c[END] - 32768) + c[XYLIMIT] > c[ELECTRODE] || !between(c[ZSTEP], 1, 100) ||
        !between(c[INTERVAL], 1, 1000) || !between(c[KP], 0, 1000000) ||
        !between(c[KI], 1, 1000000) || !between(c[ALPHA], 1, 1000) || !between(c[DRIVER], 0, 3) ||
        !between(c[STEPS], 0, 10000) || !between(c[PERIOD], 5, 1000))
        return false;
    if (c[DRIVER] && (abs(c[DIR]) != 1 || !c[STEPS]))
        return false;
    if (!c[DRIVER] && c[STEPS])
        return false;
    int resolution = abs(to_pa(c[ZERO] + 10));
    return c[TARGET] >= resolution && c[TRIP] <= abs(to_pa(1)) && c[TRIP] <= abs(to_pa(65534));
}
static bool parse_values(const char *s, int *v, int count) {
    for (int i = 0; i < count; i++) {
        if (*s != ' ')
            return false;
        ++s;
        int sign = 1;
        if (*s == '-') {
            sign = -1;
            s++;
        }
        if (*s < '0' || *s > '9')
            return false;
        int n = 0;
        while (*s >= '0' && *s <= '9') {
            n = n * 10 + (*s++ - '0');
            if (n > 1000000)
                return false;
        }
        v[i] = sign * n;
    }
    return !*s;
}
static void configure(const char *s, bool monitor) {
    if (armed || write_failed) {
        emit("ERR=LOCK_FIRST\r\n");
        return;
    }
    fast_monitor = false;
    configured = valid_filter = false;
    state = LOCKED;
    if (!parse_values(s, c, COUNT) || !settings_ok()) {
        emit("ERR=CONFIG\r\n");
        return;
    }
    if (!hw_adc_init(c[RANGE])) {
        stop("ADC_REGISTER");
        return;
    }
    if (!measure())
        return;
    configured = !monitor;
    change(MONITOR);
    emit("ADC=%d,%d,%d\r\n", c[RANGE], raw, pa);
    if (configured)
        emit("CONFIG=OK\r\n");
}
static void enable(void) {
    if (!configured || now - entered > 2000 || state != MONITOR || armed || write_failed) {
        emit("ERR=CONFIG_FIRST\r\n");
        return;
    }
    configured = false;
    if (!measure())
        return;
    if (raw <= 1 || raw >= 65534 || abs(pa) >= c[TRIP]) {
        stop("UNSAFE_INPUT");
        return;
    }
    if (!motor_prepare(c[DRIVER], &c[P1])) {
        stop("MOTOR_PINS");
        return;
    }
    armed = true;
    if (!hw_init(c[PARK])) {
        stop("DAC_INIT");
        return;
    }
    x = y = 32768;
    z = c[PARK];
    bias = 0;
    heartbeat = now;
    total_steps = 0;
    fields = 0;
    if (move(5, to_bias(c[BIAS])))
        change(READY);
}
static void coarse(int steps, bool automated) {
    if ((steps > 0 && !bias) || !c[DRIVER] || !steps || total_steps + abs(steps) > c[STEPS]) {
        stop("STEP_BUDGET");
        return;
    }
    if (!move(3, c[PARK]))
        return;
    auto_step = automated;
    remaining = abs(steps);
    step_dir = (steps > 0 ? 1 : -1) * c[DIR];
    step_at = now;
    change(COARSE);
}
static void hold(void) {
    origin = z;
    integral = 0;
    change(HOLD);
}
static void feedback(void) {
    // Scale log1p(code) like the Red Panda table, with local ADC zero and gain.
    float unit = 65536.f * abs(c[RK]) / (span[c[RANGE]] * 1000000.f);
    float e =
        logf((1 + unit * c[TARGET]) / (1 + unit * fabsf(filtered))) * (524287.f / logf(32769.f));
    float p = c[KP] * 1e-6f * e, di = c[KI] * 1e-6f * e;
    int dir = mode_sign();
    float desired = origin + dir * (integral + di + p);
    int next = (int)lroundf(desired);
    int delta = next - z;
    if (abs(delta) > c[ZSTEP])
        next = z + (delta > 0 ? 1 : -1) * c[ZSTEP];
    if (!between(next, c[PARK], c[END])) {
        stop("Z_LIMIT");
        return;
    }
    if (abs(delta) <= c[ZSTEP] || delta * dir * di < 0)
        integral += di;
    if (abs(abs(smooth) - c[TARGET]) <= c[TARGET] / 5)
        unstable = now;
    if (now - unstable > 500) {
        stop("FEEDBACK_LOST");
        return;
    }
    if (next != z)
        move(3, next);
}
static bool xy_ok(int value) { return abs(value - 32768) <= c[XYLIMIT]; }
static void point(void) {
    int tx = xb + (xe >= xb ? inc : -inc) * ix;
    int ty = yb + (ye >= yb ? inc : -inc) * iy;
    if (!move(1, tx) || !move(2, ty))
        return;
    at_position = now;
}
static void start_scan(void) {
    int mask = fields;
    fields = 0;
    if (!armed || !(state == READY || state == HOLD) || mask != 127 || inc <= 0 || !xy_ok(xb) ||
        !xy_ok(xe) || !xy_ok(yb) || !xy_ok(ye) || cc > 1 || dwell < 1 || dwell > 5000 ||
        abs(xe - xb) % inc || abs(ye - yb) % inc || (cc && state != HOLD)) {
        emit("ERR=SCAN_CONFIG_OR_HOLD\r\n");
        return;
    }
    nx = abs(xe - xb) / inc + 1;
    ny = abs(ye - yb) / inc + 1;
    if (nx > 1024 || ny > 1024) {
        emit("ERR=SIZE\r\n");
        return;
    }
    ix = iy = 0;
    change(SCAN);
    if (state == SCAN) point();
}
static void sample_pixel(void) {
    if (now - at_position < (unsigned)dwell)
        return;
    if (cc && (abs(abs(smooth) - c[TARGET]) > c[TARGET] / 5 ||
               abs(abs(pa) - c[TARGET]) > c[TARGET] / 3)) {
        if (now - at_position > (unsigned)dwell + 500)
            stop("PIXEL_TIMEOUT");
        return;
    }
    // Record actual DAC command at time of conversion, before the next PI update.
    emit("SCPOX=%05d\r\nSCPOY=%05d\r\nSCCUR=%05d\r\n", x, y, cc ? z : raw);
    if (state != SCAN)
        return;
    emit("PIX=%lu,%d,%d,%d,%d,%d\r\n", (unsigned long)now, z, raw, pa, smooth,
         c[TARGET] - abs(smooth));
    if (state != SCAN)
        return;
    if (++ix == nx) {
        ix = 0;
        iy++;
    }
    if (iy == ny) {
        emit("SCOKO=00000\r\n");
        if (state == SCAN)
            stop(NULL);
    } else
        point();
}
// Ten consecutive 1 ms samples per USB line. Never bridge a missed tick.
static void stream_adc(void) {
    static const char digits[] = "0123456789ABCDEF";
    if (!block_count || now - block_start != block_count) {
        block_count = 0;
        block_start = now;
    }
    for (unsigned i = 0; i < 4; i++)
        block[4 * block_count + i] = digits[(raw >> (12 - 4 * i)) & 15];
    if (++block_count == 10) {
        block_count = 0;
        emit("RAW=%lu,%s\r\n", (unsigned long)block_start, block);
    }
}

static void run_control(void) {
    if (!measure())
        return;
    if (state == MONITOR && fast_monitor)
        stream_adc();
    switch (state) {
    case COARSE:
        if (step_dir * c[DIR] > 0 && abs(pa) >= c[TARGET]) {
            stop("CONTACT_DURING_STEP");
            return;
        }
        if (now - step_at < (unsigned)c[PERIOD])
            break;
        step_at = now;
        if (remaining) {
            motor_step(step_dir);
            total_steps++;
            remaining--;
        } else {
            motor_off();
            emit("STEPS=%d\r\n", total_steps);
            if (auto_step) {
                valid_filter = false;
                change(APPROACH);
            } else
                change(READY);
        }
        break;
    case APPROACH:
        if (abs(pa) >= c[TARGET]) {
            if (z == c[PARK]) {
                stop("CONTACT_AT_PARK");
                return;
            }
            filtered = smooth = pa;
            hold();
            break;
        }
        if (now - entered < (unsigned)c[INTERVAL])
            break;
        entered = now;
        if (z == c[END]) {
            if (c[DRIVER])
                coarse(1, true);
            else
                stop("APPROACH_LIMIT");
        } else {
            int step = abs(c[END] - z) < c[ZSTEP] ? abs(c[END] - z) : c[ZSTEP];
            move(3, z + mode_sign() * step);
        }
        break;
    case HOLD:
        feedback();
        break;
    case SCAN:
        sample_pixel();
        if (state == SCAN && cc)
            feedback();
        break;
    case SWEEP:
        if (now - at_position >= (unsigned)curve_delay) {
            int val = curve_ch == 3 ? z : bias;
            emit("CURVE=%lu,%d,%d,%d,%d\r\n", (unsigned long)now, z, bias, raw, pa);
            if (state != SWEEP)
                return;
            if (val == curve_stop) {
                emit("DONE=CURVE\r\n");
                stop(NULL);
            } else {
                int step = abs(curve_stop - val) < curve_step ? abs(curve_stop - val) : curve_step;
                move(curve_ch, val + (val < curve_stop ? step : -step));
                at_position = now;
            }
        }
        break;
    default:
        break;
    }
    if ((armed || state == MONITOR) && now - report >= 50) {
        report = now;
        emit("LIVE=%lu,%d,%d,%d,%d,%d\r\n", (unsigned long)now, raw, pa, smooth, armed ? z : -1,
             c[TARGET] - abs(smooth));
    }
}
// Detached motor only. Fixed wiring, independent of microscope settings.
// No ADC, DAC, bias or autonomous approach here.
static void test_motor(int request, bool continuous) {
    static const int pins[4] = {56, 57, 58, 59}; // PD8..PD11
    if (state != LOCKED || configured || armed || write_failed ||
        abs(request) != (continuous ? 1 : 8)) {
        emit("ERR=ULNTEST_LOCK\r\n");
        return;
    }
    if (!motor_prepare(1, pins)) {
        stop("MOTOR_PINS");
        return;
    }
    step_at = heartbeat = last_hold = now;
    remaining = continuous ? 0 : 8;
    step_dir = request > 0 ? 1 : -1;
    change(continuous ? ULNRUN : ULNTEST);
}
void control_tick(uint32_t ms) {
    now = ms;
    if ((armed || state == ULNTEST || state == ULNRUN) && now - heartbeat > 750)
        stop("HEARTBEAT");
    if (state == ULNRUN) {
        // Ordinary GUI heartbeats must never sustain a released button.
        if (now - last_hold >= 250)
            stop("ULN_HOLD_TIMEOUT");
        else if (now - step_at >= 15) {
            step_at = now;
            motor_step(step_dir);
        }
    }
    if (state == ULNTEST && now - step_at >= 100) {
        step_at = now;
        if (remaining) {
            motor_step(step_dir);
            remaining--;
        } else {
            stop(NULL);
            emit("DONE=ULNTEST\r\n");
        }
    }
    if ((state == MONITOR || armed) && now != last_sample) {
        last_sample = now;
        run_control();
    }
    if (head != tail && hw_send(queue[tail % 64], strlen(queue[tail % 64])))
        tail++;
}
static void command(char *s) {
    int a[4];
    if (!strcmp(s, "VERSI00000")) {
        emit("VERSI=H723-STM-1\r\n");
        emit("CAP=ULNTEST\r\n");
        emit("CAP=RAW1K\r\n");
        emit("CAP=ULNRUN\r\n");
        return;
    }
    if (!strcmp(s, "@STATUS")) {
        emit("STATE=%s\r\n", names[state]);
        return;
    }
    if (!strcmp(s, "@PING")) {
        heartbeat = now;
        return;
    }
    if (!strcmp(s, "@STOP") || !strcmp(s, "SCREG00000") || !strcmp(s, "APPRE00000")) {
        stop(NULL);
        return;
    }
    if (!strcmp(s, "@ULNKEEP")) {
        if (state == ULNRUN)
            last_hold = now;
        return;
    }
    if (state == ULNTEST || state == ULNRUN) {
        stop("ULNTEST_BUSY");
        return;
    }
    if (!strncmp(s, "@ULNTEST ", 9) && parse_values(s + 8, a, 1)) {
        test_motor(a[0], false);
        return;
    }
    if (!strncmp(s, "@ULNRUN ", 8) && parse_values(s + 7, a, 1)) {
        test_motor(a[0], true);
        return;
    }
    if (!strncmp(s, "@RAW ", 5)) {
        configure(s + 4, true);
        block_count = 0;
        fast_monitor = state == MONITOR;
        return;
    }
    if (!strncmp(s, "@MON ", 5)) {
        configure(s + 4, true);
        return;
    }
    if (!strncmp(s, "@CFG ", 5)) {
        configure(s + 4, false);
        return;
    }
    if (!strcmp(s, "@ARM")) {
        enable();
        return;
    }
    if (!armed) {
        emit("ERR=LOCKED\r\n");
        return;
    }
    if (!strcmp(s, "APPRE00001") && state == READY && bias > 0 && z == c[PARK]) {
        if (abs(pa) >= c[TARGET]) {
            stop("CONTACT_AT_PARK");
            return;
        }
        change(APPROACH);
        return;
    }
    if (!strncmp(s, "@JOG ", 5) && state == READY && parse_values(s + 4, a, 1)) {
        coarse(a[0], false);
        return;
    }
    if (!strncmp(s, "@SET ", 5) && state == READY && parse_values(s + 4, a, 2)) {
        int ch = a[0], v = a[1];
        if (((ch == 1 || ch == 2) && xy_ok(v)) || (ch == 3 && between(v, c[PARK], c[END])) ||
            (ch == 5 && v >= 0 && v <= to_bias(c[BIASMAX]) && v < 4096)) {
            if (move(ch, v))
                emit("SET=%d,%d\r\n", ch, v);
            return;
        }
    }
    if (!strncmp(s, "@SWEEP ", 7) && state == READY && parse_values(s + 6, a, 4)) {
        if (((a[0] == 3 && between(a[1], c[PARK], c[END]) && a[2] <= c[ZSTEP]) ||
             (a[0] == 5 && a[1] >= 0 && a[1] <= to_bias(c[BIASMAX]) && a[1] < 4096)) &&
            a[2] > 0 && a[3] >= 1 && a[3] <= 5000) {
            curve_ch = a[0];
            curve_stop = a[1];
            curve_step = a[2];
            curve_delay = a[3];
            at_position = now;
            change(SWEEP);
            return;
        }
    }
    if (strlen(s) == 10 && (state == READY || state == HOLD)) {
        int value = 0;
        for (int i = 5; i < 10; i++) {
            if (s[i] < '0' || s[i] > '9') {
                stop("NUMBER");
                return;
            }
            value = value * 10 + s[i] - '0';
        }
        const char *keys[] = {"SCXBE", "SCXEN", "SCYBE", "SCYEN", "SCINC", "SCDLY", "SCCMO"};
        int *dest[] = {&xb, &xe, &yb, &ye, &inc, &dwell, &cc};
        for (int i = 0; i < 7; i++)
            if (!strncmp(s, keys[i], 5)) {
                *dest[i] = value;
                fields |= 1 << i;
                return;
            }
        if (!strcmp(s, "SCREG00002") || !strcmp(s, "SCREG00001")) {
            start_scan();
            return;
        }
        if (!strncmp(s, "SCMOD", 5) || !strncmp(s, "SCCIN", 5) || !strncmp(s, "SCRET", 5) ||
            !strncmp(s, "SCEZS", 5))
            return;
    }
    stop("COMMAND_OR_RANGE");
}
void control_input(char b) {
    if (b == '\r' || b == '\n') {
        if (!discard && used) {
            input[used] = 0;
            command(input);
        }
        discard = false;
        used = 0;
        return;
    }
    if (discard)
        return;
    if (used >= sizeof(input) - 1 || b < 32 || b > 126) {
        discard = true;
        stop("BAD_FRAME");
        return;
    }
    input[used++] = b;
    if (used == 10 && !memcmp(input, "VERSI00000", 10)) {
        input[used] = 0;
        command(input);
        used = 0;
    }
}
