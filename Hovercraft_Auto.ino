//ENGR 290 Autonomous Hovercraft single-file bare-metal

#ifndef F_CPU
#define F_CPU 16000000UL
#endif
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <math.h>

// run timing
#define COUNTDOWN_MS       5000UL
#define RUN_TIMEOUT_MS     120000UL

// fans 0 to 255 PWM
#define LIFT_PWM           255
#define LIFT_RAMP_MS       1000UL
#define LIFT_SETTLE_MS     1000UL
#define THRUST_MAX         235      // launch boost, corner slide, and wall stick
#define THRUST_TURN        230      // for servo turns and corner check
#define THRUST_CRUISE      200      // cruise speed
#define THRUST_RAMP_MS     400UL
#define THRUST_BOOST_MS    600UL
#define THRUST_TAPER_MS    350UL

// Servo and 3:1 Fan Gear (0=forward, +90=left, -90=right, +-180=backwards)
#define GEAR_RATIO         3.0f
#define SERVO_STRAIGHT     90.0f
#define FAN_DIR            1        // flip to -1 if L/R are swapped
#define SERVO_US_MIN       544.0f
#define SERVO_US_MAX       2400.0f
#define SERVO_SPEED_DPS    30.0f    // servo deg/s (90 fan deg/s)
#define SERVO_BLANK_DEG    3.0f
#define SERVO_BLANK_MS     300UL
#define TURN_STEP_HOLD_MS  300UL
#define SWING_SETTLE_MS    500UL
#define CORNER_DEG         60.0f    // angle into corner (front: +-60, back: +-120)
#define WALL_HUG_DEG       30.0f    // Back=+-150  Front=+-30
#define MAX_BACK_HUG_DEG   154.0f

// Heading Hold
#define HOLD_HEADING       1
#define KP_HEADING         2.2f
#define KD_HEADING         0.28f
#define MAX_CORR_FREE      28.0f    // leg 1
#define MAX_CORR_HUG       12.0f    // wall-hugging straights
#define MAX_CORR_SIDE      15.0f    // corner touching legs
#define STEER_SIGN         1
#define BACK_STEER_SIGN    -1
#define SIDE_STEER_SIGN    1
#define SIDE_GAIN          1.5f

// IMU
#define MPU_ADDR           0x68
#define MPU_Z_UP           1
#define MPU_OFFSET_CM      12.0f    // front-mounted offset from hull center
#define I2C_HZ             100000UL
#define GYRO_CAL_MS        2000UL
#define GYRO_CAL_SPREAD    300
#define WALL_CAL_SETTLE_MS 250UL
#define WALL_CAL_MS        600UL
#define WALL_CAL_SPREAD    600
#define GYRO_DEADBAND_DPS  0.3f

// Wall impact and corner check
#define HIT_WIN            30       // 30 x 5 ms = 150 ms window
#define HIT_DV             0.12f    // speed drop along travel axis (m/s)
#define HIT_PEAK_Y         0.35f    // peak decel on front/back walls (g)
#define HIT_PEAK_X         0.32f    // peak decel on left/right walls (g)
#define HIT_AXIS_RATIO     1.5f
#define BLANK_Y_MS         1000UL
#define BLANK_X_MS         700UL
#define LEG_MAX_Y_MS       12000UL
#define LEG_MAX_X_MS       10000UL
#define CORNER_STILL_G     0.12f
#define CORNER_STILL_DPS   10.0f
#define CORNER_STILL_MS    450UL
#define CORNER_MAX_MS      2500UL
#define BASE_ALPHA         0.01f
#define BASE_GATE_G        0.20f

// US
#define US_ON_RIGHT        1
#define US_OPEN_CM         60
#define US_SAMPLES         5
#define US_PERIOD_MS       60UL
#define US_TIMEOUT_MS      35UL
#define US_NO_ECHO         400
#define DECIDE_SETTLE_MS   300UL

// Loop timing
#define DT_MS              5

// Directions and states
#define DIR_F 0
#define DIR_R 1
#define DIR_B 2
#define DIR_L 3

#define ST_STOP         0
#define ST_COUNTDOWN    1
#define ST_GYRO_CAL     2
#define ST_LIFT_UP      3
#define ST_LEG          4
#define ST_WALL_CAL     5
#define ST_DECIDE       6
#define ST_CORNER_CHECK 7
#define ST_TURN         8

#define ACC_LSB_G       4096.0f
#define GYRO_LSB_DPS    65.5f
#define DEG2RAD         0.01745329f

static const float TRAVEL_DEG[4] = { 0.0f, -90.0f, 180.0f, 90.0f };

// Globals
static volatile unsigned long ms_tick = 0;

static unsigned char imu_ok = 0, imu_err = 0, yaw_valid = 0, cal_try = 0;
static float ax_g = 0, ay_g = 0, rate = 0, rate_raw = 0, rate_prev = 0;
static float gz_bias = 0, heading = 0;
static int   gz_raw = 0, cal_min = 0, cal_max = 0;
static long  cal_sum = 0;
static unsigned int cal_n = 0;

static float servo_now = SERVO_STRAIGHT, servo_goal = SERVO_STRAIGHT;
static float fan_deg = 0, fan_min = 0, fan_max = 0, turn_wp[4];
static unsigned char turn_n = 0, turn_i = 0, reached = 0, thrust_pwm = 0;
static unsigned long big_move_t = 0, reach_t = 0;

static unsigned char state = ST_STOP, dir = DIR_F, last_y = DIR_F, leg_pwm0 = 0, wall_cal_done = 0;
static signed char   hug_side = 0;  // 0=none, -1=right wall, +1=left wall
static unsigned long st_t0 = 0, run_t0 = 0, blank_ms = 0, still_t = 0, decide_wait = DECIDE_SETTLE_MS;

static float buf_a[HIT_WIN], buf_c[HIT_WIN];
static unsigned char buf_i = 0;
static float base_x = 0, base_y = 0, alpha_f = 0;

static volatile unsigned long echo_rise = 0, echo_w = 0;
static volatile unsigned char echo_st = 0;
static unsigned char us_wait = 0, us_seq = 0, nsamp = 0, seen_seq = 0;
static unsigned long us_t = 0;
static unsigned int  us_cm = US_NO_ECHO, us_samp[US_SAMPLES];

// Timer2 clock (1 ms tick, 4 us per count)

// 1 ms clock tick
ISR(TIMER2_COMPA_vect) { ms_tick++; }

// setup Timer2 for 1 ms interrupts
static void timer2_init(void) {
    TCCR2A = _BV(WGM21);
    TCCR2B = _BV(CS22);
    OCR2A  = 249;
    TIMSK2 = _BV(OCIE2A);
}

// get time in ms without interrupt tearing
static unsigned long ms_now(void) {
    unsigned char s = SREG; cli();
    unsigned long m = ms_tick;
    SREG = s;
    return m;
}

// get time in us (works inside ISRs too)
static unsigned long us_now(void) {
    unsigned char s = SREG; cli();
    unsigned long m = ms_tick;
    unsigned char t = TCNT2, f = TIFR2 & _BV(OCF2A);
    SREG = s;
    if (f && t < 249) m++;
    return m * 1000UL + (unsigned long)t * 4UL;
}

// Fans (Timer0 PWM)

// setup Timer0 PWM for lift and thrust fans (off at boot)
static void pwm_init(void) {
    PORTD &= ~(_BV(PD6) | _BV(PD5));
    DDRD  |= _BV(PD6) | _BV(PD5);
    TCCR0A = _BV(WGM01) | _BV(WGM00);
    TCCR0B = _BV(CS01) | _BV(CS00);
    OCR0A = 0; OCR0B = 0;
}

// set thrust fan speed (0 to 255)
static void set_thrust(unsigned char d) {
    thrust_pwm = d;
    if (d == 0) { TCCR0A &= ~_BV(COM0A1); PORTD &= ~_BV(PD6); }
    else        { OCR0A = d; TCCR0A |= _BV(COM0A1); }
}

// set lift fan speed (0 to 255)
static void set_lift(unsigned char d) {
    if (d == 0) { TCCR0A &= ~_BV(COM0B1); PORTD &= ~_BV(PD5); }
    else        { OCR0B = d; TCCR0A |= _BV(COM0B1); }
}

// turn both fans off
static void fans_off(void) { set_thrust(0); set_lift(0); }

// Servo and 3:1 gear

// keep v inside [lo, hi]
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// convert fan angle to servo angle (0 to 180)
static float fan_to_servo(float f) { return SERVO_STRAIGHT + (float)FAN_DIR * f / GEAR_RATIO; }

// send 0 to 180 deg angle to the servo
static void servo_write(float ang) {
    ang = clampf(ang, 0.0f, 180.0f);
    float us = SERVO_US_MIN + ang * ((SERVO_US_MAX - SERVO_US_MIN) / 180.0f);
    unsigned int ticks = (unsigned int)lroundf(us * 2.0f);
    unsigned char s = SREG; cli();
    OCR1A = ticks;
    SREG = s;
}

// setup Timer1 for 50 Hz servo signal and fan angle limits
static void servo_init(void) {
    DDRB  |= _BV(PB1);
    TCCR1A = _BV(COM1A1) | _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
    ICR1   = 39999;
    float a = (0.0f - SERVO_STRAIGHT) * GEAR_RATIO / (float)FAN_DIR;
    float b = (180.0f - SERVO_STRAIGHT) * GEAR_RATIO / (float)FAN_DIR;
    fan_min = (a < b) ? a : b;
    fan_max = (a < b) ? b : a;
    servo_write(servo_now);
}

// target fan angle for a direction (corner seek or wall hug)
static float base_fan_angle(unsigned char d) {
    if (d == DIR_F) return (float)hug_side * WALL_HUG_DEG;
    if (d == DIR_B) {
        if (hug_side < 0) return -(180.0f - WALL_HUG_DEG);
        if (hug_side > 0) return  (180.0f - WALL_HUG_DEG);
        return 180.0f;
    }
    float ang = (last_y == DIR_B) ? (180.0f - CORNER_DEG) : CORNER_DEG;
    return (d == DIR_R) ? -ang : ang;
}

// find closest reachable fan angle for direction d
static unsigned char pick_fan_angle(unsigned char d, float *out) {
    float base = base_fan_angle(d);
    for (unsigned char pass = 0; pass < 2; pass++) {
        float margin = (pass == 0 && HOLD_HEADING) ? MAX_CORR_FREE : 0.0f;
        float best = 1e9f;
        unsigned char found = 0;
        for (signed char k = -2; k <= 2; k++) {
            float c = base + 360.0f * k;
            if (c < fan_min + margin || c > fan_max - margin) continue;
            float dist = fabsf(c - fan_deg);
            if (dist < best) { best = dist; *out = c; found = 1; }
        }
        if (found) return 1;
    }
    return 0;
}

// set servo target for a given fan angle
static void fan_point(float deg) {
    float cmd = clampf(deg, fan_min, fan_max);
    servo_goal = clampf(fan_to_servo(cmd), 0.0f, 180.0f);
}

// lean fan with PD heading hold while staying under the wall-hug cap
static void fan_hold_heading(void) {
    float a = fan_deg;
#if HOLD_HEADING
    if (yaw_valid) {
        float c = -KP_HEADING * heading - KD_HEADING * rate;
        float rad = TRAVEL_DEG[dir] * DEG2RAD;
        float k_fb = cosf(rad);
        if (k_fb < 0.0f) k_fb *= (float)BACK_STEER_SIGN;
        float k_side = (float)SIDE_STEER_SIGN * SIDE_GAIN * sinf(rad);
        float lean = (float)STEER_SIGN * c * k_fb + c * k_side;
        float lim = (fabsf(k_fb) >= 0.5f) ? (hug_side ? MAX_CORR_HUG : MAX_CORR_FREE)
                                          : MAX_CORR_SIDE;
        a = fan_deg + clampf(lean, -lim, lim);
        if (dir == DIR_B && hug_side < 0) a = clampf(a, -MAX_BACK_HUG_DEG, -135.0f);
        if (dir == DIR_B && hug_side > 0) a = clampf(a,  135.0f,  MAX_BACK_HUG_DEG);
        if (dir == DIR_F && hug_side < 0) a = clampf(a, -45.0f, -(180.0f - MAX_BACK_HUG_DEG));
        if (dir == DIR_F && hug_side > 0) a = clampf(a,  (180.0f - MAX_BACK_HUG_DEG), 45.0f);
    }
#endif
    fan_point(a);
}

// move servo smoothly toward target at SERVO_SPEED_DPS
static void servo_step(unsigned long now) {
    const float step = SERVO_SPEED_DPS * (DT_MS / 1000.0f);
    float diff = servo_goal - servo_now;
    if (fabsf(diff) > SERVO_BLANK_DEG) big_move_t = now;
    if      (diff >  step) servo_now += step;
    else if (diff < -step) servo_now -= step;
    else                   servo_now  = servo_goal;
    servo_write(servo_now);
}

// true while servo is doing a big swing or just finished
static unsigned char servo_swinging(unsigned long now) {
    return (now - big_move_t) < SERVO_BLANK_MS;
}

// I2C and MPU-6050

// start I2C at 100 kHz (board has its own 3.3V pull-ups)
static void twi_init(void) {
    PORTC &= ~(_BV(PC4) | _BV(PC5));
    TWSR = 0;
    TWBR = (unsigned char)(((F_CPU / I2C_HZ) - 16UL) / 2UL);
    TWCR = _BV(TWEN);
}

// unstick I2C bus if SDA gets held low
static void twi_recover(void) {
    TWCR = 0;
    DDRC  &= ~(_BV(PC4) | _BV(PC5));
    PORTC &= ~(_BV(PC4) | _BV(PC5));
    for (unsigned char i = 0; i < 9 && !(PINC & _BV(PC4)); i++) {
        DDRC |= _BV(PC5);  _delay_us(5);
        DDRC &= ~_BV(PC5); _delay_us(5);
    }
    TWCR = _BV(TWEN);
}

// wait for I2C step to finish (with timeout so code never hangs)
static unsigned char twi_wait(void) {
    for (unsigned int n = 0; n < 3000; n++) {
        if (TWCR & _BV(TWINT)) return 1;
        _delay_us(1);
    }
    return 0;
}

// send I2C start and slave address
static unsigned char twi_start(unsigned char sla) {
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    if (!twi_wait()) return 0;
    unsigned char st = TWSR & 0xF8;
    if (st != 0x08 && st != 0x10) return 0;
    TWDR = sla;
    TWCR = _BV(TWINT) | _BV(TWEN);
    if (!twi_wait()) return 0;
    st = TWSR & 0xF8;
    return (st == 0x18 || st == 0x40);
}

// send I2C stop
static void twi_stop(void) {
    TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
    for (unsigned int n = 0; (TWCR & _BV(TWSTO)) && n < 1500; n++) _delay_us(1);
}

// send one I2C byte
static unsigned char twi_write(unsigned char d) {
    TWDR = d;
    TWCR = _BV(TWINT) | _BV(TWEN);
    return twi_wait() && (TWSR & 0xF8) == 0x28;
}

// read one I2C byte (ack=1 for more bytes, 0 for last byte)
static unsigned char twi_read(unsigned char ack, unsigned char *d) {
    TWCR = _BV(TWINT) | _BV(TWEN) | (ack ? _BV(TWEA) : 0);
    if (!twi_wait()) return 0;
    *d = TWDR;
    return 1;
}

// write one MPU register
static unsigned char mpu_write(unsigned char reg, unsigned char val) {
    unsigned char ok = twi_start(MPU_ADDR << 1) && twi_write(reg) && twi_write(val);
    twi_stop();
    if (!ok) twi_recover();
    return ok;
}

// read n bytes starting at an MPU register
static unsigned char mpu_read(unsigned char reg, unsigned char *buf, unsigned char n) {
    unsigned char ok = twi_start(MPU_ADDR << 1) && twi_write(reg) && twi_start((MPU_ADDR << 1) | 1);
    for (unsigned char i = 0; ok && i < n; i++) ok = twi_read(i < n - 1, &buf[i]);
    twi_stop();
    if (!ok) twi_recover();
    return ok;
}

// reset and configure MPU-6050 (200 Hz, 44 Hz filter, +-500 deg/s, +-8 g)
static unsigned char mpu_init(void) {
    unsigned char ok;
    if (!mpu_write(0x6B, 0x80)) return 0;
    _delay_ms(100);
    ok  = mpu_write(0x6B, 0x01);
    _delay_ms(10);
    ok &= mpu_write(0x1A, 0x03);
    ok &= mpu_write(0x19, 4);
    ok &= mpu_write(0x1B, 0x08);
    ok &= mpu_write(0x1C, 0x10);
    imu_err = 0;
    return ok;
}

// read accel X/Y and gyro Z from MPU
static unsigned char imu_read(void) {
    unsigned char b[14];
    if (!mpu_read(0x3B, b, 14)) return 0;
    int ax = (int)(((unsigned int)b[0]  << 8) | b[1]);
    int ay = (int)(((unsigned int)b[2]  << 8) | b[3]);
    int gz = (int)(((unsigned int)b[12] << 8) | b[13]);
#if MPU_Z_UP
    ax_g = (float)ax / ACC_LSB_G;
    const float gsign = 1.0f;
#else
    ax_g = -(float)ax / ACC_LSB_G;
    const float gsign = -1.0f;
#endif
    ay_g = (float)ay / ACC_LSB_G;
    gz_raw = gz;
    float r = gsign * ((float)gz - gz_bias) / GYRO_LSB_DPS;
    rate_prev = rate_raw;
    rate_raw = r;
    rate = (fabsf(r) < GYRO_DEADBAND_DPS) ? 0.0f : r;
    return 1;
}

// Ultrasonic sensor

// time the echo pulse on both edges
ISR(INT0_vect) {
    unsigned long t = us_now();
    if (PIND & _BV(PD2)) { if (echo_st == 1) { echo_rise = t; echo_st = 2; } }
    else if (echo_st == 2) { echo_w = t - echo_rise; echo_st = 3; }
}

// setup trigger/echo pins and echo interrupt
static void us_init(void) {
    DDRB  |= _BV(PB3);  PORTB &= ~_BV(PB3);
    DDRD  &= ~_BV(PD2); PORTD &= ~_BV(PD2);
    EICRA = _BV(ISC00);
    EIFR  = _BV(INTF0);
    EIMSK = _BV(INT0);
}

// ping ultrasonic every 60 ms and update us_cm
static void us_task(unsigned long now) {
    if (!us_wait) {
        if (now - us_t < US_PERIOD_MS) return;
        if ((PIND & _BV(PD2)) && (now - us_t < 250)) return;
        unsigned char s = SREG; cli(); echo_st = 1; SREG = s;
        PORTB |= _BV(PB3); _delay_us(12); PORTB &= ~_BV(PB3);
        us_t = now; us_wait = 1;
    } else {
        unsigned char s = SREG; cli();
        unsigned char st = echo_st; unsigned long w = echo_w;
        SREG = s;
        if (st == 3) {
            unsigned long cm = w / 58UL;
            us_cm = (cm < 2 || cm > 400) ? US_NO_ECHO : (unsigned int)cm;
            us_seq++; us_wait = 0; echo_st = 0;
        } else if (now - us_t >= US_TIMEOUT_MS) {
            us_cm = US_NO_ECHO;
            us_seq++; us_wait = 0; echo_st = 0;
        }
    }
}

// median of n readings (filters out bad ultrasonic spikes)
static unsigned int median_u16(unsigned int *a, unsigned char n) {
    for (unsigned char i = 1; i < n; i++) {
        unsigned int k = a[i]; signed char j = (signed char)i - 1;
        while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
        a[j + 1] = k;
    }
    return a[n / 2];
}

// Wall hit detector

// true if moving forward or backward
static unsigned char is_y(unsigned char d) { return (d == DIR_F || d == DIR_B); }

// reset hit window and accel baseline at start of a leg
static void det_reset(void) {
    for (unsigned char i = 0; i < HIT_WIN; i++) { buf_a[i] = 0; buf_c[i] = 0; }
    buf_i = 0;
    base_x = ax_g; base_y = ay_g; alpha_f = 0;
}

// check if the HC hit a wall along its travel direction (ignores side bumps)
static unsigned char det_step(unsigned char blank) {
    float a_raw = (rate_raw - rate_prev) * (1000.0f / DT_MS) * DEG2RAD;
    alpha_f += 0.20f * (a_raw - alpha_f);
    float ax = ax_g + (MPU_OFFSET_CM / 100.0f) * alpha_f / 9.81f;
    float ay = ay_g;

    float hx = ax - base_x, hy = ay - base_y;
    if (blank) { base_x += 0.05f * hx; base_y += 0.05f * hy; }
    else {
        if (fabsf(hx) < BASE_GATE_G) base_x += BASE_ALPHA * hx;
        if (fabsf(hy) < BASE_GATE_G) base_y += BASE_ALPHA * hy;
    }

    float phi = (TRAVEL_DEG[dir] - (yaw_valid ? heading : 0.0f)) * DEG2RAD;
    float ux = -sinf(phi), uy = cosf(phi);
    float along = blank ? 0.0f : (hx * ux + hy * uy);
    float cross = blank ? 0.0f : (hx * uy - hy * ux);

    buf_a[buf_i] = along; buf_c[buf_i] = cross;
    if (++buf_i >= HIT_WIN) buf_i = 0;

    float sa = 0, sc = 0, pk = 0;
    for (unsigned char i = 0; i < HIT_WIN; i++) {
        sa += buf_a[i]; sc += buf_c[i];
        if (-buf_a[i] > pk) pk = -buf_a[i];
    }
    const float k = 9.81f * (DT_MS / 1000.0f);
    float dv_a = -sa * k, dv_c = fabsf(sc) * k;

    if (blank) return 0;
    float pk_th = is_y(dir) ? HIT_PEAK_Y : HIT_PEAK_X;
    return (dv_a >= HIT_DV && pk >= pk_th && dv_a >= HIT_AXIS_RATIO * dv_c);
}

// State machine

// switch state and reset state timer
static void enter(unsigned char st, unsigned long now) { state = st; st_t0 = now; }

// clear gyro cal counters
static void cal_reset(void) { cal_sum = 0; cal_n = 0; cal_min = 32767; cal_max = -32768; }

// shut off fans and stop the run
static void run_stop(void) {
    fans_off();
    state = ST_STOP;
}

// start autonomous run from gyro calibration
static void start_run(unsigned long now) {
    fan_deg = 0; fan_point(0.0f);
    yaw_valid = 0; heading = 0; cal_try = 0;
    reached = 0; wall_cal_done = 0; hug_side = 0;
    fans_off();
    cal_reset();
    enter(ST_GYRO_CAL, now);
}

// start driving a leg in direction d
static void start_leg(unsigned char d, unsigned long b_ms, unsigned long now) {
    dir = d; blank_ms = b_ms; leg_pwm0 = thrust_pwm;
    det_reset();
    enter(ST_LEG, now);
}

// set up step-by-step fan angles to newdir and start turning
static void begin_turn(unsigned char newdir, unsigned long now) {
    float a;
    if (!pick_fan_angle(newdir, &a)) { run_stop(); return; }
    float start = fan_deg;
    turn_n = 0; turn_i = 0;
    if (start < -40.0f && start > -85.0f && a < -135.0f) {
        turn_wp[turn_n++] = -90.0f; turn_wp[turn_n++] = -120.0f; turn_wp[turn_n++] = a;
    } else if (start > 40.0f && start < 85.0f && a > 135.0f) {
        turn_wp[turn_n++] =  90.0f; turn_wp[turn_n++] =  120.0f; turn_wp[turn_n++] = a;
    } else if (start < -95.0f && start > -145.0f && fabsf(a) < 40.0f) {
        turn_wp[turn_n++] = -90.0f; turn_wp[turn_n++] =  -60.0f; turn_wp[turn_n++] = a;
    } else if (start > 95.0f && start < 145.0f && fabsf(a) < 40.0f) {
        turn_wp[turn_n++] =  90.0f; turn_wp[turn_n++] =   60.0f; turn_wp[turn_n++] = a;
    } else if (fabsf(a - start) > 150.0f) {
        float step = (a - start) / 3.0f;
        turn_wp[turn_n++] = start + step; turn_wp[turn_n++] = start + 2.0f * step; turn_wp[turn_n++] = a;
    } else {
        turn_wp[turn_n++] = a;
    }
    fan_deg = turn_wp[0];
    set_thrust(THRUST_TURN);
    dir = newdir; reached = 0;
    enter(ST_TURN, now);
}

// on wall hit or timeout: straighten to 0/180 on front/back wall, or check corner on side wall
static void wall_reached(unsigned long now) {
    if (is_y(dir)) {
        hug_side = 0;
        fan_deg = (dir == DIR_F) ? 0.0f : ((fan_deg < 0.0f) ? -180.0f : 180.0f);
        fan_point(fan_deg);
        set_thrust(THRUST_MAX);
        if (!wall_cal_done) {
            cal_reset();
            enter(ST_WALL_CAL, now);
        } else {
            nsamp = 0; seen_seq = us_seq; decide_wait = DECIDE_SETTLE_MS;
            enter(ST_DECIDE, now);
        }
    } else {
        set_thrust(THRUST_TURN);
        still_t = now;
        enter(ST_CORNER_CHECK, now);
    }
}

// pick left or right corner from ultrasonic readings
static void decide_side(unsigned long now) {
    unsigned int d = median_u16(us_samp, US_SAMPLES);
    unsigned char us_dir  = US_ON_RIGHT ? DIR_R : DIR_L;
    unsigned char opp_dir = US_ON_RIGHT ? DIR_L : DIR_R;
    unsigned char side = (d > US_OPEN_CM) ? us_dir : opp_dir;
    last_y = dir;
    begin_turn(side, now);
}

// main 200 Hz control loop (IMU update, state machine, servo slew)
static void control_step(unsigned long now) {
    if (imu_ok) {
        if (imu_read()) {
            imu_err = 0;
            if (yaw_valid) heading += rate * (DT_MS / 1000.0f);
            if (state == ST_GYRO_CAL || (state == ST_WALL_CAL && (now - st_t0) >= WALL_CAL_SETTLE_MS)) {
                cal_sum += gz_raw; cal_n++;
                if (gz_raw < cal_min) cal_min = gz_raw;
                if (gz_raw > cal_max) cal_max = gz_raw;
            }
        } else if (++imu_err >= 20) {
            imu_ok = 0;
            run_stop();
        }
    }

    if (state >= ST_LIFT_UP && (now - run_t0) >= RUN_TIMEOUT_MS) run_stop();

    switch (state) {
    case ST_STOP:
        fans_off();
        break;

    case ST_COUNTDOWN:
        fans_off();
        if (now - st_t0 >= COUNTDOWN_MS) start_run(now);
        break;

    case ST_GYRO_CAL:
        fans_off();
        fan_point(0.0f);
        if (now - st_t0 >= GYRO_CAL_MS) {
            if (cal_n < 50) { run_stop(); break; }
            if ((long)cal_max - cal_min > GYRO_CAL_SPREAD && ++cal_try < 3) {
                cal_reset(); enter(ST_GYRO_CAL, now);
                break;
            }
            gz_bias = (float)cal_sum / (float)cal_n;
            heading = 0; yaw_valid = 1;
            run_t0 = now;
            enter(ST_LIFT_UP, now);
        }
        break;

    case ST_LIFT_UP: {
        unsigned long el = now - st_t0;
        set_lift(el >= LIFT_RAMP_MS ? LIFT_PWM : (unsigned char)((unsigned long)LIFT_PWM * el / LIFT_RAMP_MS));
        set_thrust(0);
        fan_deg = 0; fan_point(0.0f);
        if (el >= LIFT_RAMP_MS + LIFT_SETTLE_MS) {
            last_y = DIR_F;
            start_leg(DIR_F, BLANK_Y_MS, now);
        }
    } break;

    case ST_LEG: {
        unsigned long el = now - st_t0;
        set_lift(LIFT_PWM);
        unsigned char pwm;
        if (el < THRUST_RAMP_MS && leg_pwm0 < THRUST_MAX) {
            unsigned int d = (unsigned int)leg_pwm0
                           + (unsigned int)((unsigned long)(THRUST_MAX - leg_pwm0) * el / THRUST_RAMP_MS);
            pwm = (d > THRUST_MAX) ? THRUST_MAX : (unsigned char)d;
        } else if (!is_y(dir) || el < THRUST_BOOST_MS) {
            pwm = THRUST_MAX;
        } else if (el < THRUST_BOOST_MS + THRUST_TAPER_MS) {
            unsigned long te = el - THRUST_BOOST_MS;
            unsigned int drop = (unsigned int)((unsigned long)(THRUST_MAX - THRUST_CRUISE) * te / THRUST_TAPER_MS);
            pwm = (drop >= THRUST_MAX - THRUST_CRUISE) ? THRUST_CRUISE : (unsigned char)(THRUST_MAX - drop);
        } else {
            pwm = THRUST_CRUISE;
        }
        set_thrust(pwm);
        fan_hold_heading();

        unsigned char blank = (el < blank_ms) || servo_swinging(now);
        unsigned long limit = is_y(dir) ? LEG_MAX_Y_MS : LEG_MAX_X_MS;
        if (det_step(blank) || el >= limit) wall_reached(now);
    } break;

    case ST_WALL_CAL:
        set_lift(LIFT_PWM);
        set_thrust(THRUST_MAX);
        fan_point(fan_deg);
        base_x += 0.05f * (ax_g - base_x);
        base_y += 0.05f * (ay_g - base_y);
        if (now - st_t0 >= WALL_CAL_SETTLE_MS + WALL_CAL_MS) {
            heading = 0;
            if (cal_n >= 40 && ((long)cal_max - cal_min) <= WALL_CAL_SPREAD)
                gz_bias = (float)cal_sum / (float)cal_n;
            wall_cal_done = 1; nsamp = 0; seen_seq = us_seq; decide_wait = 0;
            enter(ST_DECIDE, now);
        }
        break;

    case ST_DECIDE:
        set_lift(LIFT_PWM);
        set_thrust(THRUST_MAX);
        fan_point(fan_deg);
        if (us_seq != seen_seq) {
            seen_seq = us_seq;
            if (now - st_t0 >= decide_wait && nsamp < US_SAMPLES) us_samp[nsamp++] = us_cm;
        }
        if (nsamp >= US_SAMPLES) decide_side(now);
        break;

    case ST_CORNER_CHECK: {
        set_lift(LIFT_PWM);
        set_thrust(THRUST_TURN);
        fan_point(fan_deg);
        float hx = ax_g - base_x, hy = ay_g - base_y;
        base_x += 0.02f * hx; base_y += 0.02f * hy;
        if (fabsf(hx) > CORNER_STILL_G || fabsf(hy) > CORNER_STILL_G || fabsf(rate) > CORNER_STILL_DPS)
            still_t = now;
        if ((now - still_t >= CORNER_STILL_MS) || (now - st_t0 >= CORNER_MAX_MS)) {
            hug_side = (dir == DIR_R) ? -1 : 1;
            begin_turn((last_y == DIR_F) ? DIR_B : DIR_F, now);
        }
    } break;

    case ST_TURN:
        set_lift(LIFT_PWM);
        set_thrust(THRUST_TURN);
        fan_point(turn_wp[turn_i]);
        if (!reached && fabsf(servo_now - servo_goal) < 0.5f) { reached = 1; reach_t = now; }
        if (reached) {
            if (turn_i + 1 < turn_n) {
                if (now - reach_t >= TURN_STEP_HOLD_MS) {
                    turn_i++; fan_deg = turn_wp[turn_i]; reached = 0;
                }
            } else if (now - reach_t >= SWING_SETTLE_MS) {
                start_leg(dir, is_y(dir) ? BLANK_Y_MS : BLANK_X_MS, now);
            }
        }
        break;
    }

    servo_step(now);
}

// status LED (slow blink=countdown, solid=run, fast blink=no IMU, off=stopped)
static void led_task(unsigned long now) {
    unsigned char on = (state == ST_COUNTDOWN) ? ((now / 500) & 1)
                     : (state >= ST_GYRO_CAL)  ? 1
                     : !imu_ok                 ? ((now / 100) & 1)
                     : 0;
    if (on) PORTB |= _BV(PB5); else PORTB &= ~_BV(PB5);
}

// init hardware and run main loop
int main(void) {
    cli();
    DDRB  |= _BV(PB5); PORTB &= ~_BV(PB5);
    DDRD  |= _BV(PD7) | _BV(PD4); PORTD &= ~(_BV(PD7) | _BV(PD4));
    pwm_init();
    servo_init();
    timer2_init();
    twi_init();
    us_init();
    sei();

    _delay_ms(50);
    imu_ok = mpu_init();

    unsigned long now = ms_now();
    if (imu_ok) enter(ST_COUNTDOWN, now);

    unsigned long tick = now;
    for (;;) {
        now = ms_now();
        us_task(now);
        if ((unsigned long)(now - tick) >= DT_MS) {
            tick += DT_MS;
            if ((unsigned long)(now - tick) > 50) tick = now;
            control_step(now);
        }
        led_task(now);
    }
}
