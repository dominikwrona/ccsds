/*
 * telemetry_generator.c — spacecraft-side telemetry source
 *
 * Simulates three subsystems producing CCSDS Space Packets at different rates:
 *
 *   APID 0x001  HOUSEKEEPING   1 Hz  — temperature, voltage, current, uptime
 *   APID 0x002  ATTITUDE       5 Hz  — quaternion + angular rates
 *   APID 0x003  PAYLOAD        0.2 Hz (every 5 s) — science spectrum sample
 *
 * Acts as a TCP server on :5000.  The ground station connects, and this
 * process streams raw CCSDS packets (no framing layer — the ground station
 * re-frames using the Packet Data Length field in the primary header).
 *
 * Only one ground-station connection is accepted at a time.  If the ground
 * disconnects, the server loops back and waits for the next connection while
 * continuing to update internal sensor state.
 *
 * Build:
 *   gcc -Wall -Wextra -O2 -o telemetry_generator telemetry_generator.c ccsds.c -lm
 *
 * Usage:
 *   ./telemetry_generator [port]   (default port: 5000)
 */

#include "ccsds.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

/* ── Configuration ──────────────────────────────────────────────────────────── */

#define DEFAULT_PORT        5000
#define TICK_HZ             10          /* main loop frequency              */
#define TICK_NS             (1000000000L / TICK_HZ)

/* How many ticks between each telemetry type */
#define HK_EVERY_TICKS      (TICK_HZ / 1)    /*  1 Hz */
#define ATT_EVERY_TICKS     (TICK_HZ / 5)    /*  5 Hz */
#define PLD_EVERY_TICKS     (TICK_HZ * 5)    /*  0.2 Hz */

#define SPECTRUM_BINS       16          /* payload science spectrum width   */
#define TX_BUF_LEN          512

/* J2000 epoch as a Unix timestamp (2000-01-01 12:00:00 UTC, ignoring TAI) */
#define J2000_UNIX_OFFSET   946728000u

/* ── Telemetry payload structs (packed, big-endian values written manually) ── */

/* Housekeeping — APID 0x001 */
typedef struct {
    int16_t  temp_battery_cdeg;   /* battery temperature, centi-degrees C   */
    int16_t  temp_cpu_cdeg;       /* CPU temperature, centi-degrees C        */
    uint16_t voltage_3v3_mv;      /* 3.3 V rail voltage, millivolts          */
    uint16_t voltage_5v_mv;       /* 5 V rail voltage, millivolts            */
    uint16_t current_ma;          /* total draw, milliamps                   */
    uint8_t  battery_pct;         /* state of charge, 0-100                  */
    uint8_t  subsystem_flags;     /* bit flags: which subsystems are alive   */
    uint32_t uptime_s;            /* seconds since boot                      */
} hk_payload_t;

/* Attitude — APID 0x002 */
typedef struct {
    int32_t  q0_e7;   /* quaternion scalar,   scaled by 1e7 (±1.0000000) */
    int32_t  q1_e7;   /* quaternion vector x, scaled by 1e7               */
    int32_t  q2_e7;   /* quaternion vector y, scaled by 1e7               */
    int32_t  q3_e7;   /* quaternion vector z, scaled by 1e7               */
    int16_t  wx_mdps; /* angular rate x, milli-deg/s                      */
    int16_t  wy_mdps; /* angular rate y, milli-deg/s                      */
    int16_t  wz_mdps; /* angular rate z, milli-deg/s                      */
    uint8_t  mode;    /* 0=tumbling, 1=detumbling, 2=nadir-pointed        */
    uint8_t  pad;
} att_payload_t;

/* Payload / science — APID 0x003 */
typedef struct {
    uint16_t spectrum[SPECTRUM_BINS]; /* ADC counts per frequency bin       */
    uint16_t integration_ms;          /* integration time used              */
    uint8_t  gain_code;               /* amplifier gain setting             */
    uint8_t  flags;                   /* 0x01=saturated, 0x02=dark-current  */
} pld_payload_t;

/* ── Internal sensor state ──────────────────────────────────────────────────── */

typedef struct {
    /* Housekeeping */
    double   temp_battery;   /* degrees C  */
    double   temp_cpu;
    double   voltage_3v3;    /* volts      */
    double   voltage_5v;
    double   current;        /* amps       */
    double   battery_pct;
    uint32_t uptime_s;
    uint8_t  subsystem_flags;

    /* Attitude (unit quaternion) */
    double   q[4];           /* q0 scalar, q1 q2 q3 vector */
    double   omega[3];       /* angular rates, deg/s */
    uint8_t  att_mode;

    /* Payload */
    double   spectrum_base[SPECTRUM_BINS];
    uint16_t integration_ms;
    uint8_t  gain_code;
} sensor_state_t;

/* ── Global state ───────────────────────────────────────────────────────────── */

static volatile sig_atomic_t g_running = 1;

static uint16_t g_seq[2048];   /* per-APID sequence counters, indexed by APID */

/* ── Signal handler ─────────────────────────────────────────────────────────── */

static void on_signal(int sig)
{
    (void)sig;
    g_running = 0;
}

static void setup_signals(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;   /* no SA_RESTART — blocking calls must return EINTR */
    sigaction(SIGINT,  &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

/* ── Timestamp helpers ──────────────────────────────────────────────────────── */

static void fill_secondary_hdr(ccsds_secondary_hdr_t *shdr, uint8_t subsystem_id)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    /* Coarse time: seconds since J2000 */
    shdr->coarse_time  = (uint32_t)((uint64_t)ts.tv_sec > J2000_UNIX_OFFSET
                                    ? (uint64_t)ts.tv_sec - J2000_UNIX_OFFSET
                                    : 0u);
    /* Fine time: nanoseconds → 1/65536 s ticks */
    shdr->fine_time    = (uint16_t)((uint64_t)ts.tv_nsec * 65536u / 1000000000u);
    shdr->subsystem_id = subsystem_id;
    shdr->reserved     = 0;
}

/* ── Pseudo-random noise ────────────────────────────────────────────────────── */

/* Returns a small Gaussian-ish perturbation in [-scale, +scale]. */
static double noise(double scale)
{
    /* Box-Muller would be overkill; simple uniform noise is fine for a demo */
    return scale * (2.0 * ((double)rand() / RAND_MAX) - 1.0);
}

/* ── Sensor state initialisation ────────────────────────────────────────────── */

static void sensor_init(sensor_state_t *s)
{
    s->temp_battery   = 22.0;
    s->temp_cpu       = 38.0;
    s->voltage_3v3    = 3.30;
    s->voltage_5v     = 5.00;
    s->current        = 1.20;
    s->battery_pct    = 85.0;
    s->uptime_s       = 0;
    s->subsystem_flags = 0x07;   /* bits: HK|ATT|PLD all alive */

    /* Identity quaternion — spacecraft starts non-rotating */
    s->q[0] = 1.0; s->q[1] = 0.0; s->q[2] = 0.0; s->q[3] = 0.0;
    s->omega[0] = 0.1; s->omega[1] = -0.05; s->omega[2] = 0.03; /* deg/s */
    s->att_mode = 2;   /* nadir-pointed */

    for (int i = 0; i < SPECTRUM_BINS; i++) {
        /* Gaussian-ish spectral peak around bin 8 */
        double x = (i - 8.0) / 3.0;
        s->spectrum_base[i] = 2000.0 * exp(-0.5 * x * x) + 300.0;
    }
    s->integration_ms = 100;
    s->gain_code      = 2;
}

/* ── Sensor state update (called every tick) ────────────────────────────────── */

static void sensor_update(sensor_state_t *s)
{
    s->uptime_s++;   /* one tick = one second for uptime purposes */

    /* Housekeeping drift */
    s->temp_battery  += noise(0.02);
    s->temp_cpu      += noise(0.05);
    s->voltage_3v3   += noise(0.002);
    s->voltage_5v    += noise(0.003);
    s->current       += noise(0.01);
    s->battery_pct   -= 0.001 + noise(0.0005);  /* slowly discharging */
    if (s->battery_pct < 0.0) s->battery_pct = 0.0;

    /* Attitude — integrate angular rates (simple Euler, small angle, demo only) */
    double dt = 1.0 / TICK_HZ;
    double half_angle = 0.5 * (s->omega[2] * dt * M_PI / 180.0);
    double dq[4] = { cos(half_angle), 0, 0, sin(half_angle) };

    /* Quaternion multiply: q = q ⊗ dq */
    double q0 = s->q[0]*dq[0] - s->q[1]*dq[1] - s->q[2]*dq[2] - s->q[3]*dq[3];
    double q1 = s->q[0]*dq[1] + s->q[1]*dq[0] + s->q[2]*dq[3] - s->q[3]*dq[2];
    double q2 = s->q[0]*dq[2] - s->q[1]*dq[3] + s->q[2]*dq[0] + s->q[3]*dq[1];
    double q3 = s->q[0]*dq[3] + s->q[1]*dq[2] - s->q[2]*dq[1] + s->q[3]*dq[0];

    /* Renormalise */
    double mag = sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    s->q[0] = q0/mag; s->q[1] = q1/mag;
    s->q[2] = q2/mag; s->q[3] = q3/mag;

    s->omega[0] += noise(0.001);
    s->omega[1] += noise(0.001);
    s->omega[2] += noise(0.001);
}

/* ── Packet builders ────────────────────────────────────────────────────────── */

/*
 * All payload structs are serialised field-by-field into network byte order
 * rather than casting directly, so there are no struct-padding surprises
 * when the ground station runs on a different compiler/arch.
 */

static int build_housekeeping(uint8_t *buf, size_t buf_len,
                               const sensor_state_t *s)
{
    ccsds_secondary_hdr_t shdr;
    fill_secondary_hdr(&shdr, 0x01);

    /* Serialise HK payload to a temporary buffer */
    uint8_t payload[sizeof(hk_payload_t)];
    size_t  off = 0;

    int16_t  tb  = (int16_t)(s->temp_battery * 100.0);
    int16_t  tc  = (int16_t)(s->temp_cpu     * 100.0);
    uint16_t v3  = (uint16_t)(s->voltage_3v3 * 1000.0);
    uint16_t v5  = (uint16_t)(s->voltage_5v  * 1000.0);
    uint16_t cur = (uint16_t)(s->current     * 1000.0);
    uint8_t  bat = (uint8_t )(s->battery_pct > 100.0 ? 100 : s->battery_pct);

    payload[off++] = (uint8_t)(tb  >> 8); payload[off++] = (uint8_t)tb;
    payload[off++] = (uint8_t)(tc  >> 8); payload[off++] = (uint8_t)tc;
    payload[off++] = (uint8_t)(v3  >> 8); payload[off++] = (uint8_t)v3;
    payload[off++] = (uint8_t)(v5  >> 8); payload[off++] = (uint8_t)v5;
    payload[off++] = (uint8_t)(cur >> 8); payload[off++] = (uint8_t)cur;
    payload[off++] = bat;
    payload[off++] = s->subsystem_flags;
    payload[off++] = (uint8_t)(s->uptime_s >> 24);
    payload[off++] = (uint8_t)(s->uptime_s >> 16);
    payload[off++] = (uint8_t)(s->uptime_s >>  8);
    payload[off++] = (uint8_t)(s->uptime_s & 0xFF);

    return ccsds_encode(buf, buf_len,
                        CCSDS_TYPE_TM, APID_HOUSEKEEPING,
                        g_seq[APID_HOUSEKEEPING]++ & 0x3FFFu,
                        &shdr, payload, (uint16_t)off);
}

static int build_attitude(uint8_t *buf, size_t buf_len,
                           const sensor_state_t *s)
{
    ccsds_secondary_hdr_t shdr;
    fill_secondary_hdr(&shdr, 0x02);

    int32_t q0 = (int32_t)(s->q[0]     * 1e7);
    int32_t q1 = (int32_t)(s->q[1]     * 1e7);
    int32_t q2 = (int32_t)(s->q[2]     * 1e7);
    int32_t q3 = (int32_t)(s->q[3]     * 1e7);
    int16_t wx = (int16_t)(s->omega[0] * 1000.0);
    int16_t wy = (int16_t)(s->omega[1] * 1000.0);
    int16_t wz = (int16_t)(s->omega[2] * 1000.0);

    uint8_t payload[sizeof(att_payload_t)];
    size_t  off = 0;

    payload[off++] = (uint8_t)(q0 >> 24); payload[off++] = (uint8_t)(q0 >> 16);
    payload[off++] = (uint8_t)(q0 >>  8); payload[off++] = (uint8_t)q0;
    payload[off++] = (uint8_t)(q1 >> 24); payload[off++] = (uint8_t)(q1 >> 16);
    payload[off++] = (uint8_t)(q1 >>  8); payload[off++] = (uint8_t)q1;
    payload[off++] = (uint8_t)(q2 >> 24); payload[off++] = (uint8_t)(q2 >> 16);
    payload[off++] = (uint8_t)(q2 >>  8); payload[off++] = (uint8_t)q2;
    payload[off++] = (uint8_t)(q3 >> 24); payload[off++] = (uint8_t)(q3 >> 16);
    payload[off++] = (uint8_t)(q3 >>  8); payload[off++] = (uint8_t)q3;
    payload[off++] = (uint8_t)(wx >> 8);  payload[off++] = (uint8_t)wx;
    payload[off++] = (uint8_t)(wy >> 8);  payload[off++] = (uint8_t)wy;
    payload[off++] = (uint8_t)(wz >> 8);  payload[off++] = (uint8_t)wz;
    payload[off++] = s->att_mode;
    payload[off++] = 0; /* pad */

    return ccsds_encode(buf, buf_len,
                        CCSDS_TYPE_TM, APID_ATTITUDE,
                        g_seq[APID_ATTITUDE]++ & 0x3FFFu,
                        &shdr, payload, (uint16_t)off);
}

static int build_payload(uint8_t *buf, size_t buf_len,
                          const sensor_state_t *s)
{
    ccsds_secondary_hdr_t shdr;
    fill_secondary_hdr(&shdr, 0x03);

    uint8_t payload[sizeof(pld_payload_t)];
    size_t  off = 0;

    for (int i = 0; i < SPECTRUM_BINS; i++) {
        double v = s->spectrum_base[i] + noise(50.0);
        if (v < 0.0) v = 0.0;
        if (v > 65535.0) v = 65535.0;
        uint16_t bin = (uint16_t)v;
        payload[off++] = (uint8_t)(bin >> 8);
        payload[off++] = (uint8_t)bin;
    }
    payload[off++] = (uint8_t)(s->integration_ms >> 8);
    payload[off++] = (uint8_t)s->integration_ms;
    payload[off++] = s->gain_code;
    payload[off++] = 0x00;   /* flags: nominal */

    return ccsds_encode(buf, buf_len,
                        CCSDS_TYPE_TM, APID_PAYLOAD,
                        g_seq[APID_PAYLOAD]++ & 0x3FFFu,
                        &shdr, payload, (uint16_t)off);
}

/* ── TCP server helpers ─────────────────────────────────────────────────────── */

static int create_server_socket(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { perror("socket"); return -1; }

    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_addr.s_addr = INADDR_ANY,
        .sin_port        = htons(port),
    };
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind"); close(fd); return -1;
    }
    if (listen(fd, 1) < 0) {
        perror("listen"); close(fd); return -1;
    }
    return fd;
}

/*
 * Send all bytes in buf to the connected socket.
 * Returns false if the connection is broken.
 */
static bool send_all(int sock, const uint8_t *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(sock, buf + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) return false;
        sent += (size_t)n;
    }
    return true;
}

/* ── Monotonic sleep until next tick ───────────────────────────────────────── */

static void sleep_until(struct timespec *next)
{
    /* Only advance next when the sleep actually completes (rc == 0).
     * On EINTR (signal received) we leave next unchanged so the caller's
     * g_running check fires immediately and we do not skip a tick boundary. */
    if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL) == 0) {
        next->tv_nsec += TICK_NS;
        if (next->tv_nsec >= 1000000000L) {
            next->tv_nsec -= 1000000000L;
            next->tv_sec++;
        }
    }
}

/* ── Main ───────────────────────────────────────────────────────────────────── */

int main(int argc, char *argv[])
{
    uint16_t port = DEFAULT_PORT;
    if (argc > 1) port = (uint16_t)atoi(argv[1]);

    setup_signals();

    srand((unsigned)time(NULL));
    memset(g_seq, 0, sizeof(g_seq));

    sensor_state_t sensors;
    sensor_init(&sensors);

    int server_fd = create_server_socket(port);
    if (server_fd < 0) return 1;

    printf("[spacecraft] telemetry_generator listening on :%u\n", port);
    printf("[spacecraft] APIDs: HK=0x%03X @1Hz  ATT=0x%03X @5Hz  PLD=0x%03X @0.2Hz\n",
           APID_HOUSEKEEPING, APID_ATTITUDE, APID_PAYLOAD);

    while (g_running) {
        printf("[spacecraft] waiting for ground station connection...\n");

        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);
        int conn_fd = accept(server_fd, (struct sockaddr *)&client_addr, &addr_len);
        if (conn_fd < 0) {
            if (g_running) perror("accept");
            break;
        }
        printf("[spacecraft] ground station connected from %s\n",
               inet_ntoa(client_addr.sin_addr));

        /* Tick loop — runs while the connection is alive */
        struct timespec next_tick;
        clock_gettime(CLOCK_MONOTONIC, &next_tick);

        uint32_t tick = 0;
        uint8_t  tx_buf[TX_BUF_LEN];
        bool     link_ok = true;

        while (g_running && link_ok) {
            sleep_until(&next_tick);

            sensor_update(&sensors);
            tick++;

            /* Housekeeping @ 1 Hz */
            if (tick % HK_EVERY_TICKS == 0) {
                int len = build_housekeeping(tx_buf, sizeof(tx_buf), &sensors);
                if (len > 0) {
                    link_ok = send_all(conn_fd, tx_buf, (size_t)len);
                    if (link_ok)
                        printf("[spacecraft] TX HK  seq=%4u  uptime=%us\n",
                               (g_seq[APID_HOUSEKEEPING] - 1) & 0x3FFFu,
                               sensors.uptime_s);
                }
            }

            /* Attitude @ 5 Hz */
            if (tick % ATT_EVERY_TICKS == 0) {
                int len = build_attitude(tx_buf, sizeof(tx_buf), &sensors);
                if (len > 0)
                    link_ok = send_all(conn_fd, tx_buf, (size_t)len);
            }

            /* Payload science @ 0.2 Hz */
            if (tick % PLD_EVERY_TICKS == 0) {
                int len = build_payload(tx_buf, sizeof(tx_buf), &sensors);
                if (len > 0) {
                    link_ok = send_all(conn_fd, tx_buf, (size_t)len);
                    if (link_ok)
                        printf("[spacecraft] TX PLD seq=%4u\n",
                               (g_seq[APID_PAYLOAD] - 1) & 0x3FFFu);
                }
            }
        }

        printf("[spacecraft] ground station disconnected\n");
        close(conn_fd);
    }

    close(server_fd);
    printf("[spacecraft] shutting down\n");
    return 0;
}
