/*
 * Blue Pill black-box logger firmware.
 *
 * Samples MPU9250 (IMU) over bit-banged I2C1 (PB6=SCL, PB7=SDA) and GPS
 * NMEA over USART2 (PA3=RX) at a fixed rate, packs compact binary records
 * into a 4KB ring buffer in SRAM at a known address so the ESP32 SWD probe
 * can read it back over the debug port (no UART link needed).
 *
 * Ring buffer header (32 bytes) at 0x20003F00:
 *   +0  u32 magic           = 0x4C4F4731 ("LOG1")
 *   +4  u32 record_size     = 40
 *   +8  u32 capacity        = ring buffer bytes / record_size
 *   +12 u32 write_index     = next record slot
 *   +16 u32 total_written   = lifetime count (wraps)
 *   +20 u32 rate_hz         = sample rate
 *   +24 u32 running         = 1 once sampling starts
 *   +28 u32 reserved
 *
 * Ring buffer data at 0x20004000.
 *
 * Record layout (40 bytes):
 *   +0  u32 t_ms
 *   +4  i16 ax, ay, az      (accel, LSB units 16384 = 1g)
 *   +10 i16 gx, gy, gz      (gyro, LSB units 16.4 = 1dps @ +-2000dps)
 *   +16 i16 mx, my, mz      (mag, raw AK8963 counts)
 *   +22 i16 temp            (degC = (raw/333.87)+21, LSB raw)
 *   +24 i32 lat             (deg * 1e7)
 *   +28 i32 lon             (deg * 1e7)
 *   +32 i16 alt             (m)
 *   +34 u16 speed_cm_s      (ground speed, cm/s)
 *   +36 u16 heading         (deg * 10)
 *   +38 u8  fix             (0/1)
 *   +39 u8  sats
 */

#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#define RCC_BASE   0x40021000u
#define RCC_APB2ENR (*(volatile unsigned int *)(RCC_BASE + 0x18))
#define RCC_APB1ENR (*(volatile unsigned int *)(RCC_BASE + 0x1C))

#define GPIOA_BASE 0x40010800u
#define GPIOB_BASE 0x40010C00u
#define GPIOA_CRL  (*(volatile unsigned int *)(GPIOA_BASE + 0x00))
#define GPIOA_CRH  (*(volatile unsigned int *)(GPIOA_BASE + 0x04))
#define GPIOA_BSRR (*(volatile unsigned int *)(GPIOA_BASE + 0x10))
#define GPIOB_CRL  (*(volatile unsigned int *)(GPIOB_BASE + 0x00))
#define GPIOB_ODR  (*(volatile unsigned int *)(GPIOB_BASE + 0x0C))
#define GPIOB_IDR  (*(volatile unsigned int *)(GPIOB_BASE + 0x08))
#define GPIOB_BSRR (*(volatile unsigned int *)(GPIOB_BASE + 0x10))

#define USART2_BASE 0x40004400u
#define USART2_SR  (*(volatile unsigned int *)(USART2_BASE + 0x00))
#define USART2_DR  (*(volatile unsigned int *)(USART2_BASE + 0x04))
#define USART2_BRR (*(volatile unsigned int *)(USART2_BASE + 0x08))
#define USART2_CR1 (*(volatile unsigned int *)(USART2_BASE + 0x0C))

#define SYST_CSR (*(volatile unsigned int *)0xE000E010u)
#define SYST_RVR (*(volatile unsigned int *)0xE000E014u)
#define SYST_CVR (*(volatile unsigned int *)0xE000E018u)

#define PIN_SCL 6
#define PIN_SDA 7
#define PIN_GPS_RX 3

#define MPU9250_ADDR 0x68u
#define AK8963_ADDR  0x0Cu

#define LOG_HEADER_BASE  0x20003F00u
#define LOG_BUFFER_BASE  0x20004000u
#define LOG_BUFFER_SIZE  4096u
#define RECORD_SIZE      40
#define CAPACITY         (LOG_BUFFER_SIZE / RECORD_SIZE)

#define LOG_MAGIC 0x4C4F4731u  /* "LOG1" */

/* Diagnostics block at fixed SRAM address (probe-readable):
 *   diag[0] = MPU9250 WHO_AM_I byte (0 or 0x71)
 *   diag[1] = i2c who_am_i read status
 *   diag[2] = first i2c_reg_write status during init
 *   diag[3] = mpu9250_ok flag
 *   diag[4..7] = first 4 addresses (8-bit form) that ACKed a bus scan
 */
#define DIAG_BASE 0x20003000u
#define DIAG(n) (*(volatile unsigned int *)(DIAG_BASE + ((n) * 4)))

static volatile unsigned long g_ms = 0;

static int gps_fix = 0;
static int gps_sats = 0;
static long gps_lat = 0;
static long gps_lon = 0;
static short gps_alt = 0;
static unsigned int gps_speed = 0;
static unsigned int gps_heading = 0;

/* ---------------- bit-banged I2C (no external pull-ups) ----------------
 *
 * STM32F1 GPIO has no true internal pull-up usable in output mode, so:
 *   - SCL (PB6): push-pull output, always driven by the MCU.
 *   - SDA (PB7): switched on the fly between "input with pull-up" (released
 *     high, IDR readable) and "open-drain output low" (driving a 0).
 * The weak internal pull-up (~40k) is fine at bit-bang speeds.
 */

#define PINCFG_SDA_INPUT_PU  0x8u   /* MODE=00, CNF=10 (input, pull-up) */
#define PINCFG_SDA_OD_LOW    0x7u   /* MODE=01, CNF=11 (open-drain out) */
#define PINCFG_SCL_PP        0x1u   /* MODE=01, CNF=00 (push-pull out) */

#define CRL_CFG(port_crl, pin, cfg) do { \
    (port_crl) = ((port_crl) & ~(0xFu << ((pin) * 4))) | ((cfg) << ((pin) * 4)); \
} while (0)

#define SCL_HI() do { GPIOB_BSRR = (1u << PIN_SCL); } while (0)
#define SCL_LO() do { GPIOB_BSRR = (1u << (PIN_SCL + 16)); } while (0)
#define SDA_READ() ((GPIOB_IDR >> PIN_SDA) & 1u)

static void sda_release(void)
{
    /* input with pull-up: ODR bit must be 1 to select pull-up */
    GPIOB_ODR |= (1u << PIN_SDA);
    CRL_CFG(GPIOB_CRL, PIN_SDA, PINCFG_SDA_INPUT_PU);
}

static void sda_drive_low(void)
{
    GPIOB_ODR &= ~(1u << PIN_SDA);
    CRL_CFG(GPIOB_CRL, PIN_SDA, PINCFG_SDA_OD_LOW);
}

static void i2c_delay(void)
{
    volatile int i;
    for (i = 0; i < 500; i++) ;
}

static void i2c_start(void)
{
    sda_release(); SCL_HI(); i2c_delay();
    sda_drive_low(); i2c_delay();
    SCL_LO(); i2c_delay();
}

static void i2c_stop(void)
{
    sda_drive_low(); i2c_delay();
    SCL_HI(); i2c_delay();
    sda_release(); i2c_delay();
}

static int i2c_write_byte(unsigned char b)
{
    int i;
    for (i = 7; i >= 0; i--) {
        if (b & (1u << i)) sda_release(); else sda_drive_low();
        SCL_HI(); i2c_delay();
        SCL_LO(); i2c_delay();
    }
    sda_release();
    SCL_HI(); i2c_delay();
    int ack = !SDA_READ();
    SCL_LO(); i2c_delay();
    return ack;
}

static unsigned char i2c_read_byte(int ack)
{
    unsigned char b = 0;
    int i;
    sda_release();
    for (i = 0; i < 8; i++) {
        SCL_HI(); i2c_delay();
        b = (b << 1) | SDA_READ();
        SCL_LO(); i2c_delay();
    }
    if (ack) sda_drive_low(); else sda_release();
    SCL_HI(); i2c_delay();
    SCL_LO(); i2c_delay();
    sda_release();
    return b;
}

static int i2c_reg_write(unsigned char addr, unsigned char reg, unsigned char val)
{
    int ok;
    i2c_start();
    ok = i2c_write_byte(addr << 1);
    ok = i2c_write_byte(reg) && ok;
    ok = i2c_write_byte(val) && ok;
    i2c_stop();
    return ok;
}

static int i2c_reg_read(unsigned char addr, unsigned char reg,
                        unsigned char *out, int n)
{
    int ok = 0, i;
    i2c_start();
    ok = i2c_write_byte(addr << 1);
    ok = i2c_write_byte(reg) && ok;
    i2c_start();
    ok = i2c_write_byte((addr << 1) | 1) && ok;
    for (i = 0; i < n; i++)
        out[i] = i2c_read_byte(i < (n - 1));
    i2c_stop();
    return ok;
}

/* ---------------- MPU9250 ---------------- */

static void i2c_scan(unsigned int *out, int max)
{
    unsigned int found = 0;
    unsigned char a;
    for (a = 8; a < 128 && found < (unsigned int)max; a++) {
        int ok;
        i2c_start();
        ok = i2c_write_byte(a);
        i2c_stop();
        if (ok) out[found++] = a;
    }
}

static int mpu9250_ok = 0;

static short rd16(const unsigned char *b)
{
    return (short)(((unsigned short)b[0] << 8) | b[1]);
}

static void mpu9250_init(void)
{
    unsigned char id = 0;
    int r = i2c_reg_read(MPU9250_ADDR, 0x75, &id, 1);
    DIAG(0) = id;
    DIAG(1) = (unsigned int)r;
    if (r && id == 0x71) {
        mpu9250_ok = 1;
        DIAG(2) = i2c_reg_write(MPU9250_ADDR, 0x6B, 0x00);
        i2c_reg_write(MPU9250_ADDR, 0x1A, 0x03);
        i2c_reg_write(MPU9250_ADDR, 0x1B, 0x18);
        i2c_reg_write(MPU9250_ADDR, 0x1C, 0x10);
        i2c_reg_write(MPU9250_ADDR, 0x37, 0x02);
        i2c_reg_write(AK8963_ADDR, 0x0A, 0x16);
    }
    DIAG(3) = (unsigned int)mpu9250_ok;
    DIAG(4) = DIAG(5) = DIAG(6) = DIAG(7) = 0;
    i2c_scan((unsigned int *)DIAG_BASE + 4, 4);
}

static void mpu9250_read(int16_t *accel, int16_t *gyro, int16_t *mag, int16_t *temp)
{
    unsigned char d[14];
    int i;
    if (!mpu9250_ok) {
        for (i = 0; i < 3; i++) { accel[i] = 0; gyro[i] = 0; mag[i] = 0; }
        *temp = 0;
        return;
    }
    if (i2c_reg_read(MPU9250_ADDR, 0x3B, d, 14)) {
        accel[0] = rd16(&d[0]); accel[1] = rd16(&d[2]); accel[2] = rd16(&d[4]);
        *temp = rd16(&d[6]);
        gyro[0] = rd16(&d[8]);  gyro[1] = rd16(&d[10]); gyro[2] = rd16(&d[12]);
    } else {
        for (i = 0; i < 3; i++) { accel[i] = 0; gyro[i] = 0; }
        *temp = 0;
    }
    if (i2c_reg_read(AK8963_ADDR, 0x03, d, 6)) {
        mag[0] = rd16(&d[0]); mag[1] = rd16(&d[2]); mag[2] = rd16(&d[4]);
    } else {
        mag[0] = 0; mag[1] = 0; mag[2] = 0;
    }
}

/* ---------------- USART2 (GPS, 9600 8N1) ---------------- */

static void usart2_init(void)
{
    /* 36MHz PCLK1 / 9600 -> BRR = 3750 (mantissa 234, fraction 6) */
    USART2_BRR = (36u * 1000000u / 9600u) << 4;   /* close enough for NMEA */
    USART2_CR1 = 0x2000u | 0x0008u | 0x0004u;     /* UE | RE | TE */
}

static int usart2_rx_byte(void)
{
    if (USART2_SR & 0x20)
        return (int)(USART2_DR & 0xFF);
    return -1;
}

/* ---------------- NMEA line collector + parser ---------------- */

static void gps_handle_line(const char *line, int len)
{
    static char fields[16][16];
    int nf = 0, i, cur = 0, col = 0;
    if (len < 6 || line[0] != '$') return;

    for (i = 1; i < len; i++) {
        if (line[i] == ',' || line[i] == '*' || line[i] == '\r' || line[i] == '\n') {
            if (col < 16) { fields[col][cur] = 0; col++; cur = 0; }
            if (line[i] == '*') break;
        } else {
            if (col < 16 && cur < 15) fields[col][cur++] = line[i];
        }
    }
    nf = col;

    if (nf < 4) return;

    if (strncmp(line, "$GPGGA", 6) == 0 || strncmp(line, "$GNGGA", 6) == 0) {
        if (nf > 9) {
            gps_fix  = atoi(fields[6]) > 0 ? 1 : 0;
            gps_sats = atoi(fields[7]);
            gps_alt  = (short)atoi(fields[9]);
            if (fields[2][0] && fields[4][0]) {
                gps_lat = (long)(atof(fields[2]) * 1e7);
                gps_lon = (long)(atof(fields[4]) * 1e7);
            }
        }
    } else if (strncmp(line, "$GPRMC", 6) == 0 || strncmp(line, "$GNRMC", 6) == 0) {
        if (nf > 8) {
            gps_speed   = (unsigned int)(atof(fields[7]) * 51.4444);  /* knots->cm/s */
            gps_heading = (unsigned int)(atof(fields[8]) * 10.0);
        }
    }
}

/* ---------------- logging ---------------- */

static void log_init(void)
{
    volatile unsigned int *hdr = (volatile unsigned int *)LOG_HEADER_BASE;
    unsigned char *buf = (unsigned char *)LOG_BUFFER_BASE;
    int i;
    for (i = 0; i < 32; i++) buf[i] = 0;
    hdr[0] = LOG_MAGIC;
    hdr[1] = RECORD_SIZE;
    hdr[2] = CAPACITY;
    hdr[3] = 0;   /* write index */
    hdr[4] = 0;   /* total written */
    hdr[5] = 20;  /* rate hz */
    hdr[6] = 0;   /* running */
    hdr[7] = 0;
}

static void log_record(int16_t *accel, int16_t *gyro, int16_t *mag, int16_t temp)
{
    volatile unsigned int *hdr = (volatile unsigned int *)LOG_HEADER_BASE;
    unsigned char *buf = (unsigned char *)LOG_BUFFER_BASE;
    unsigned int wix = hdr[3];
    unsigned char *r = buf + (wix % CAPACITY) * RECORD_SIZE;
    unsigned int i = 0;
#define PUT8(v) do { r[i++] = (unsigned char)(v); } while (0)
#define PUT16(v) do { PUT8((v) & 0xFF); PUT8(((v) >> 8) & 0xFF); } while (0)
#define PUT32(v) do { PUT16((v) & 0xFFFF); PUT16(((v) >> 16) & 0xFFFF); } while (0)
    PUT32((unsigned long)g_ms);
    PUT16(accel[0]); PUT16(accel[1]); PUT16(accel[2]);
    PUT16(gyro[0]);  PUT16(gyro[1]);  PUT16(gyro[2]);
    PUT16(mag[0]);   PUT16(mag[1]);   PUT16(mag[2]);
    PUT16(temp);
    PUT32((unsigned long)gps_lat);
    PUT32((unsigned long)gps_lon);
    PUT16((short)gps_alt);
    PUT16(gps_speed);
    PUT16(gps_heading);
    PUT8((unsigned char)gps_fix);
    PUT8((unsigned char)gps_sats);
#undef PUT8
#undef PUT16
#undef PUT32

    hdr[3] = (wix + 1) % CAPACITY;
    hdr[4] = hdr[4] + 1;
    hdr[6] = 1;
}

/* ---------------- SysTick 1ms ---------------- */

void SysTick_Handler(void)
{
    g_ms++;
}

/* ---------------- main ---------------- */

int main(void)
{
    int16_t accel[3], gyro[3], mag[3], temp;
    static char line[128];
    int li = 0;
    unsigned long next = 50;

    RCC_APB2ENR |= (1u << 2) | (1u << 3);        /* IOPAEN | IOPBEN */
    RCC_APB1ENR |= (1u << 17);                    /* USART2EN */

    /* PB6 = SCL push-pull out 10MHz, PB7 = SDA (input pull-up / OD low, switched) */
    GPIOB_CRL &= ~(0xFFu << (PIN_SCL * 4));
    GPIOB_CRL &= ~(0xFFu << (PIN_SDA * 4));
    CRL_CFG(GPIOB_CRL, PIN_SCL, PINCFG_SCL_PP);
    sda_release();
    SCL_HI();

    /* PA3 = USART2_RX floating input (00 00), PA2 = USART2_TX AF push-pull 50MHz (10 11) */
    GPIOA_CRL &= ~(0xFFu << (PIN_GPS_RX * 4));
    GPIOA_CRL |=  (0x4u << (PIN_GPS_RX * 4));     /* floating input */
    GPIOA_CRL &= ~(0xFFu << (2 * 4));
    GPIOA_CRL |=  (0xBu << (2 * 4));              /* PA2 AF push-pull 50MHz */

    SYST_RVR = 72000 - 1;                          /* 1ms @ 72MHz */
    SYST_CSR = 0x07;

    usart2_init();
    mpu9250_init();
    log_init();

    for (;;) {
        /* GPS NMEA line collector (9600 baud) */
        int c = usart2_rx_byte();
        if (c >= 0) {
            if (c == '\n') {
                line[li] = 0;
                gps_handle_line(line, li);
                li = 0;
            } else if (li < 126) {
                line[li++] = (char)c;
            }
        }

        /* fixed-rate sampling */
        if ((unsigned long)g_ms >= next) {
            next += 50;                            /* 20 Hz */
            mpu9250_read(accel, gyro, mag, &temp);
            log_record(accel, gyro, mag, temp);
        }
    }
}
