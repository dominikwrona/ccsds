/*
 * ground_station.c — ground-side CCSDS TM receiver + ncurses dashboard
 *
 * Connects (TCP client) to the spacecraft on TM_PORT, re-frames the raw byte
 * stream back into CCSDS Space Packets, validates CRC, and dispatches by APID
 * to update a live ncurses display.  TC packets can be sent back to the
 * spacecraft's TC server on TC_PORT via keypress.
 *
 * Re-framing strategy (no out-of-band length signal needed):
 *   1. Read exactly 6 bytes → Primary Header.
 *   2. Extract Packet Data Length field (bytes 4-5, big-endian).
 *   3. Read exactly (data_length + 1) more bytes → complete packet.
 *   4. Hand the reassembled buffer to ccsds_decode().
 *
 * Threading model:
 *   rx_thread  — blocking TCP I/O, decode, update shared gs_data_t under mutex.
 *   main thread — ncurses rendering + keyboard, snapshots gs_data_t under mutex.
 *
 * Build:
 *   gcc -Wall -Wextra -O2 -o ground_station ground_station.c ccsds.c \
 *       -lncurses -lpthread -lm
 *
 * Usage:
 *   ./ground_station [spacecraft-ip [tm-port [tc-port]]]
 *   ./ground_station 192.168.1.10          # defaults: TM=5000, TC=5001
 */

#include "ccsds.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <pthread.h>

#include <ncurses.h>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

/* ── Configuration ──────────────────────────────────────────────────────────── */

#define DEFAULT_SC_IP       "127.0.0.1"
#define DEFAULT_TM_PORT     5000
#define DEFAULT_TC_PORT     5001
#define UI_REFRESH_MS       100
#define RECONNECT_DELAY_S   2
#define SPECTRUM_BINS       16

/* Maximum packet wire length: 6-byte primary header + 65536 data bytes */
#define RX_BUF_MAX  (CCSDS_PRIMARY_HDR_LEN + 65536u + 1u)

/* ── ncurses color pairs ─────────────────────────────────────────────────────── */

#define CP_TITLE    1   /* white on blue  — title bar          */
#define CP_LABEL    2   /* cyan on default — section headers   */
#define CP_OK       3   /* green on default — nominal values   */
#define CP_WARN     4   /* yellow on default — caution         */
#define CP_ERR      5   /* red on default — fault / no data    */
#define CP_SPECTRUM 6   /* green on default — spectrum bars    */
#define CP_DIM      7   /* white on default — secondary text   */

/* ── Decoded telemetry structures ───────────────────────────────────────────── */

typedef struct {
    double   temp_battery;   /* °C  */
    double   temp_cpu;       /* °C  */
    double   voltage_3v3;    /* V   */
    double   voltage_5v;     /* V   */
    double   current;        /* A   */
    uint8_t  battery_pct;
    uint8_t  subsystem_flags;
    uint32_t uptime_s;
    uint32_t coarse_time;
    uint16_t seq_count;
} gs_hk_t;

typedef struct {
    double  q[4];       /* unit quaternion: scalar q0, then vector q1 q2 q3 */
    double  omega[3];   /* angular velocity x/y/z, deg/s                     */
    uint8_t mode;       /* 0=tumbling  1=detumbling  2=nadir-pointed         */
    uint32_t coarse_time;
    uint16_t seq_count;
} gs_att_t;

typedef struct {
    uint16_t spectrum[SPECTRUM_BINS];
    uint16_t integration_ms;
    uint8_t  gain_code;
    uint8_t  flags;
    uint32_t coarse_time;
    uint16_t seq_count;
} gs_pld_t;

/* ── Shared data (protected by gs_state_t.mu) ───────────────────────────────── */

typedef struct {
    /* Connection */
    bool     connected;
    char     sc_ip[64];
    uint16_t tm_port;
    uint16_t tc_port;
    char     status_msg[128];

    /* Statistics */
    uint64_t pkts_rx;
    uint64_t crc_errors;
    uint64_t seq_errors;
    time_t   last_rx_time;

    /* Per-APID sequence gap detection (14-bit counters) */
    uint16_t last_seq[2048];
    bool     seq_seen[2048];

    /* Latest decoded telemetry */
    bool     hk_valid;
    gs_hk_t  hk;

    bool     att_valid;
    gs_att_t att;

    bool     pld_valid;
    gs_pld_t pld;
} gs_data_t;

typedef struct {
    pthread_mutex_t        mu;
    volatile sig_atomic_t  running;
    gs_data_t              d;
} gs_state_t;

/* ── Globals ─────────────────────────────────────────────────────────────────── */

static gs_state_t G;
static uint16_t   g_tc_seq;   /* per-session TC sequence counter */

/* ── Signal handling ─────────────────────────────────────────────────────────── */

static void on_signal(int sig)
{
    (void)sig;
    G.running = 0;
}

static void setup_signals(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;   /* no SA_RESTART — let blocking calls return EINTR */
    sigaction(SIGINT,  &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

/* ── Big-endian read helpers ─────────────────────────────────────────────────── */

static inline uint16_t r16(const uint8_t *b)
{
    return (uint16_t)((unsigned)b[0] << 8 | b[1]);
}
static inline int16_t r16s(const uint8_t *b)
{
    return (int16_t)r16(b);
}
static inline uint32_t r32(const uint8_t *b)
{
    return (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16
         | (uint32_t)b[2] <<  8 | (uint32_t)b[3];
}
static inline int32_t r32s(const uint8_t *b)
{
    return (int32_t)r32(b);
}

/* ── APID payload parsers ────────────────────────────────────────────────────── */

/*
 * Each parser reverses the explicit big-endian serialisation done by
 * the corresponding build_*() function in telemetry_generator.c.
 */

static void parse_hk(const ccsds_packet_t *pkt)
{
    if (pkt->user_data_len < 16) return;
    const uint8_t *d = pkt->user_data;

    gs_hk_t h;
    h.temp_battery   = r16s(d +  0) / 100.0;   /* centi-°C → °C   */
    h.temp_cpu       = r16s(d +  2) / 100.0;
    h.voltage_3v3    = r16 (d +  4) / 1000.0;  /* mV → V          */
    h.voltage_5v     = r16 (d +  6) / 1000.0;
    h.current        = r16 (d +  8) / 1000.0;  /* mA → A          */
    h.battery_pct    = d[10];
    h.subsystem_flags= d[11];
    h.uptime_s       = r32 (d + 12);
    h.coarse_time    = pkt->secondary_hdr.coarse_time;
    h.seq_count      = pkt->seq_count;

    pthread_mutex_lock(&G.mu);
    G.d.hk       = h;
    G.d.hk_valid = true;
    pthread_mutex_unlock(&G.mu);
}

static void parse_att(const ccsds_packet_t *pkt)
{
    if (pkt->user_data_len < 22) return;
    const uint8_t *d = pkt->user_data;

    gs_att_t a;
    a.q[0]    = r32s(d +  0) / 1e7;   /* ×10^7 int → float */
    a.q[1]    = r32s(d +  4) / 1e7;
    a.q[2]    = r32s(d +  8) / 1e7;
    a.q[3]    = r32s(d + 12) / 1e7;
    a.omega[0]= r16s(d + 16) / 1000.0; /* milli-°/s → °/s  */
    a.omega[1]= r16s(d + 18) / 1000.0;
    a.omega[2]= r16s(d + 20) / 1000.0;
    a.mode    = d[22];
    a.coarse_time = pkt->secondary_hdr.coarse_time;
    a.seq_count   = pkt->seq_count;

    pthread_mutex_lock(&G.mu);
    G.d.att       = a;
    G.d.att_valid = true;
    pthread_mutex_unlock(&G.mu);
}

static void parse_pld(const ccsds_packet_t *pkt)
{
    const size_t min_len = (size_t)SPECTRUM_BINS * 2 + 4;
    if (pkt->user_data_len < min_len) return;
    const uint8_t *d = pkt->user_data;

    gs_pld_t p;
    for (int i = 0; i < SPECTRUM_BINS; i++)
        p.spectrum[i] = r16(d + i * 2);
    size_t off        = (size_t)SPECTRUM_BINS * 2;
    p.integration_ms  = r16(d + off); off += 2;
    p.gain_code       = d[off++];
    p.flags           = d[off];
    p.coarse_time     = pkt->secondary_hdr.coarse_time;
    p.seq_count       = pkt->seq_count;

    pthread_mutex_lock(&G.mu);
    G.d.pld       = p;
    G.d.pld_valid = true;
    pthread_mutex_unlock(&G.mu);
}

/* ── Sequence gap detection ──────────────────────────────────────────────────── */

/* Called with G.mu held. */
static void check_seq(uint16_t apid, uint16_t seq)
{
    if (G.d.seq_seen[apid]) {
        uint16_t expected = (G.d.last_seq[apid] + 1u) & 0x3FFFu;
        if (seq != expected)
            G.d.seq_errors++;
    }
    G.d.last_seq[apid] = seq;
    G.d.seq_seen[apid] = true;
}

/* ── TCP helpers ─────────────────────────────────────────────────────────────── */

/* Receive exactly `len` bytes; returns false on disconnection or error. */
static bool recv_exact(int sock, uint8_t *buf, size_t len)
{
    size_t received = 0;
    while (received < len) {
        ssize_t n = recv(sock, buf + received, len - received, 0);
        if (n <= 0) return false;
        received += (size_t)n;
    }
    return true;
}

/* ── RX thread ───────────────────────────────────────────────────────────────── */

static void *rx_thread(void *arg)
{
    (void)arg;
    static uint8_t pkt_buf[RX_BUF_MAX];

    while (G.running) {
        /* Open connection to spacecraft TM server */
        int sock = socket(AF_INET, SOCK_STREAM, 0);
        if (sock < 0) { sleep(RECONNECT_DELAY_S); continue; }

        struct sockaddr_in sc = {
            .sin_family = AF_INET,
            .sin_port   = htons(G.d.tm_port),
        };
        inet_pton(AF_INET, G.d.sc_ip, &sc.sin_addr);

        if (connect(sock, (struct sockaddr *)&sc, sizeof(sc)) < 0) {
            close(sock);
            pthread_mutex_lock(&G.mu);
            G.d.connected = false;
            snprintf(G.d.status_msg, sizeof(G.d.status_msg),
                     "Cannot reach %s:%u — retrying in %ds",
                     G.d.sc_ip, G.d.tm_port, RECONNECT_DELAY_S);
            pthread_mutex_unlock(&G.mu);
            sleep(RECONNECT_DELAY_S);
            continue;
        }

        pthread_mutex_lock(&G.mu);
        G.d.connected = true;
        snprintf(G.d.status_msg, sizeof(G.d.status_msg),
                 "Connected to %s:%u", G.d.sc_ip, G.d.tm_port);
        pthread_mutex_unlock(&G.mu);

        /* ── Packet re-framing loop ── */
        while (G.running) {
            /* Step 1: read Primary Header (always 6 bytes) */
            if (!recv_exact(sock, pkt_buf, CCSDS_PRIMARY_HDR_LEN)) break;

            /* Step 2: Packet Data Length field tells us how many bytes follow */
            uint16_t data_len_field = r16(pkt_buf + 4);
            size_t   data_field_len = (size_t)data_len_field + 1u;
            size_t   total_len      = CCSDS_PRIMARY_HDR_LEN + data_field_len;

            if (total_len > RX_BUF_MAX) break;   /* desync guard */

            /* Step 3: read the rest of the packet */
            if (!recv_exact(sock, pkt_buf + CCSDS_PRIMARY_HDR_LEN, data_field_len)) break;

            /* Step 4: decode and validate */
            ccsds_packet_t pkt;
            ccsds_status_t rc = ccsds_decode(pkt_buf, total_len, &pkt);

            pthread_mutex_lock(&G.mu);
            G.d.pkts_rx++;
            G.d.last_rx_time = time(NULL);
            if (rc == CCSDS_ERR_CRC_FAIL) {
                G.d.crc_errors++;
                pthread_mutex_unlock(&G.mu);
                continue;
            }
            if (rc == CCSDS_OK)
                check_seq(pkt.apid, pkt.seq_count);
            pthread_mutex_unlock(&G.mu);

            if (rc != CCSDS_OK) continue;

            /* Step 5: dispatch to per-APID parser */
            switch (pkt.apid) {
                case APID_HOUSEKEEPING: parse_hk(&pkt);  break;
                case APID_ATTITUDE:     parse_att(&pkt); break;
                case APID_PAYLOAD:      parse_pld(&pkt); break;
                default: break;
            }
        }

        pthread_mutex_lock(&G.mu);
        G.d.connected = false;
        snprintf(G.d.status_msg, sizeof(G.d.status_msg),
                 "Link lost — reconnecting...");
        pthread_mutex_unlock(&G.mu);

        close(sock);
        sleep(RECONNECT_DELAY_S);
    }
    return NULL;
}

/* ── TC sender ───────────────────────────────────────────────────────────────── */

static void send_tc(uint8_t cmd_code)
{
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) return;

    struct sockaddr_in sc = {
        .sin_family = AF_INET,
        .sin_port   = htons(G.d.tc_port),
    };
    inet_pton(AF_INET, G.d.sc_ip, &sc.sin_addr);

    if (connect(sock, (struct sockaddr *)&sc, sizeof(sc)) < 0) {
        close(sock);
        pthread_mutex_lock(&G.mu);
        snprintf(G.d.status_msg, sizeof(G.d.status_msg),
                 "TC: spacecraft not listening on :%u (not yet implemented)",
                 G.d.tc_port);
        pthread_mutex_unlock(&G.mu);
        return;
    }

    uint8_t buf[64];
    int len = ccsds_encode(buf, sizeof(buf),
                           CCSDS_TYPE_TC, APID_COMMAND,
                           g_tc_seq++ & 0x3FFFu,
                           NULL, &cmd_code, 1);
    if (len > 0)
        send(sock, buf, (size_t)len, MSG_NOSIGNAL);

    close(sock);

    pthread_mutex_lock(&G.mu);
    snprintf(G.d.status_msg, sizeof(G.d.status_msg),
             "TC sent — cmd=0x%02X  seq=%u",
             cmd_code, (g_tc_seq - 1u) & 0x3FFFu);
    pthread_mutex_unlock(&G.mu);
}

/* ── ncurses rendering helpers ───────────────────────────────────────────────── */

static void attr_set_pair(int pair, bool bold)
{
    attr_t a = COLOR_PAIR(pair) | (bold ? A_BOLD : 0);
    attrset(a);
}

/* Draw a full-width section separator with an embedded label. */
static void draw_section(int row, const char *label)
{
    attr_set_pair(CP_LABEL, true);
    mvhline(row, 0, ACS_HLINE, COLS);
    mvprintw(row, 2, " %s ", label);
    attrset(A_NORMAL);
}

/* Print a key-value pair; key in CP_LABEL, value in normal. */
static void kv(int row, int col, const char *key, const char *fmt, ...)
{
    attr_set_pair(CP_LABEL, false);
    mvprintw(row, col, "%s", key);
    attrset(A_NORMAL);

    va_list ap;
    va_start(ap, fmt);
    char val[64];
    vsnprintf(val, sizeof(val), fmt, ap);
    va_end(ap);

    mvprintw(row, col + (int)strlen(key), "%s", val);
}

/*
 * Draw the 16-bin spectrum as a single row of Unicode block characters.
 * Heights: space ▁ ▂ ▃ ▄ ▅ ▆ ▇ █  (9 levels, 0-8)
 */
static void draw_spectrum(int row, int col, const uint16_t *bins, int n)
{
    static const char *block[] = { " ","▁","▂","▃","▄","▅","▆","▇","█" };

    uint16_t peak = 1;
    for (int i = 0; i < n; i++)
        if (bins[i] > peak) peak = bins[i];

    attr_set_pair(CP_SPECTRUM, true);
    move(row, col);
    for (int i = 0; i < n; i++) {
        int idx = (int)round((double)bins[i] / peak * 8.0);
        if (idx < 0) idx = 0;
        if (idx > 8) idx = 8;
        addstr(block[idx]);
    }
    attrset(A_NORMAL);
}

/* ── Full UI redraw ──────────────────────────────────────────────────────────── */

static void ui_draw(const gs_data_t *d)
{
    erase();

    /* ── Row 0: title bar ── */
    attr_set_pair(CP_TITLE, true);
    mvhline(0, 0, ' ', COLS);
    mvprintw(0, 2, "CCSDS Ground Station");
    mvprintw(0, COLS - 24, "SC %s:%u", d->sc_ip, d->tm_port);
    attrset(A_NORMAL);

    /* ── Row 1: link status + status message ── */
    if (d->connected) {
        attr_set_pair(CP_OK, true);
        mvprintw(1, 2, "[ LINK UP ]");
    } else {
        attr_set_pair(CP_ERR, true);
        mvprintw(1, 2, "[NO LINK  ]");
    }
    attrset(A_NORMAL);
    mvprintw(1, 15, "%s", d->status_msg);

    /* ── Row 2: packet statistics ── */
    attr_set_pair(CP_DIM, false);
    mvprintw(2, 2, "RX: %-8llu  CRC err: %-5llu  Seq gaps: %-5llu",
             (unsigned long long)d->pkts_rx,
             (unsigned long long)d->crc_errors,
             (unsigned long long)d->seq_errors);
    if (d->last_rx_time) {
        long long age = (long long)(time(NULL) - d->last_rx_time);
        mvprintw(2, 58, "Last RX %llds ago", age);
    }
    attrset(A_NORMAL);

    /* ══════════════════════════════ HOUSEKEEPING ══════════════════════════════ */
    draw_section(3, "HOUSEKEEPING  APID 0x001  1 Hz");

    if (d->hk_valid) {
        const gs_hk_t *h = &d->hk;

        /* Row 4 */
        kv(4,  2, "Battery temp: ", "%.1f °C",  h->temp_battery);
        kv(4, 41, "CPU temp: ",     "%.1f °C",  h->temp_cpu);

        /* Row 5 */
        kv(5,  2, "3.3V rail: ",    "%.3f V",   h->voltage_3v3);
        kv(5, 41, "5V rail: ",      "%.3f V",   h->voltage_5v);

        /* Row 6 — current + battery bar */
        kv(6,  2, "Current: ",      "%.3f A",   h->current);
        kv(6, 41, "Battery: ",      "%u%%  [",  h->battery_pct);

        int bar_col = (h->battery_pct < 20) ? CP_ERR  :
                      (h->battery_pct < 50) ? CP_WARN : CP_OK;
        int fill = (int)(h->battery_pct / 10);   /* 0-10 chars */
        attr_set_pair(bar_col, false);
        for (int i = 0; i < 10; i++) addch(i < fill ? '#' : '-');
        attrset(A_NORMAL);
        addch(']');

        /* Row 7 — uptime + subsystem flags */
        uint32_t up = h->uptime_s;
        kv(7,  2, "Uptime: ",
           "%02u:%02u:%02u  seq %u",
           up / 3600, (up / 60) % 60, up % 60, h->seq_count);

        mvprintw(7, 41, "Subsystems: ");
        struct { const char *name; uint8_t bit; } subs[] = {
            {"HK", 0x1}, {"ATT", 0x2}, {"PLD", 0x4}
        };
        for (int i = 0; i < 3; i++) {
            bool alive = h->subsystem_flags & subs[i].bit;
            attr_set_pair(alive ? CP_OK : CP_ERR, false);
            printw("%s ", subs[i].name);
        }
        attrset(A_NORMAL);

    } else {
        attr_set_pair(CP_DIM, false);
        mvprintw(5, 4, "(awaiting housekeeping telemetry...)");
        attrset(A_NORMAL);
    }

    /* ══════════════════════════════ ATTITUDE ══════════════════════════════════ */
    draw_section(8, "ATTITUDE  APID 0x002  5 Hz");

    if (d->att_valid) {
        const gs_att_t *a = &d->att;

        static const char *mode_str[] = {"TUMBLING", "DETUMBLING", "NADIR-POINTED"};
        static const int   mode_col[] = {CP_ERR,     CP_WARN,      CP_OK};
        const char *ms  = (a->mode <= 2) ? mode_str[a->mode] : "UNKNOWN";
        int         mc  = (a->mode <= 2) ? mode_col[a->mode] : CP_ERR;

        /* Row 9 — ADCS mode */
        mvprintw(9, 2, "Mode: ");
        attr_set_pair(mc, true);
        printw("%-14s", ms);
        attrset(A_NORMAL);
        mvprintw(9, 41, "seq %u", a->seq_count);

        /* Row 10 — quaternion */
        mvprintw(10, 2, "Q: [%+.7f,  %+.7f,  %+.7f,  %+.7f]",
                 a->q[0], a->q[1], a->q[2], a->q[3]);

        /* Row 11 — angular rates */
        mvprintw(11, 2, "\xcf\x89: X=%+7.3f\xc2\xb0/s  Y=%+7.3f\xc2\xb0/s  Z=%+7.3f\xc2\xb0/s",
                 a->omega[0], a->omega[1], a->omega[2]);
        /* \xcf\x89 = ω (UTF-8),  \xc2\xb0 = ° */

    } else {
        attr_set_pair(CP_DIM, false);
        mvprintw(10, 4, "(awaiting attitude telemetry...)");
        attrset(A_NORMAL);
    }

    /* ══════════════════════════════ PAYLOAD ═══════════════════════════════════ */
    draw_section(12, "PAYLOAD SCIENCE  APID 0x003  0.2 Hz");

    if (d->pld_valid) {
        const gs_pld_t *p = &d->pld;

        const char *flag_str = (p->flags == 0x00) ? "OK"
                             : (p->flags & 0x01)  ? "SATURATED"
                             :                       "DARK CURRENT";
        int flag_col = (p->flags == 0) ? CP_OK : CP_WARN;

        /* Row 13 — metadata */
        kv(13, 2, "Gain: ",        "%u",       p->gain_code);
        kv(13, 14, "Integration: ", "%u ms",   p->integration_ms);
        mvprintw(13, 38, "Flags: ");
        attr_set_pair(flag_col, false);
        printw("%-12s", flag_str);
        attrset(A_NORMAL);
        mvprintw(13, 60, "seq %u", p->seq_count);

        /* Row 14 — spectrum bar chart */
        mvprintw(14, 2, "Spectrum: ");
        draw_spectrum(14, 12, p->spectrum, SPECTRUM_BINS);

        /* Row 15 — peak annotation */
        uint16_t peak = 0; int peak_bin = 0;
        for (int i = 0; i < SPECTRUM_BINS; i++)
            if (p->spectrum[i] > peak) { peak = p->spectrum[i]; peak_bin = i; }
        kv(15, 2, "Peak: ", "bin %2d = %5u ADC counts", peak_bin, peak);

    } else {
        attr_set_pair(CP_DIM, false);
        mvprintw(14, 4, "(awaiting payload telemetry...)");
        attrset(A_NORMAL);
    }

    /* ══════════════════════════════ COMMANDS ══════════════════════════════════ */
    char tc_label[48];
    snprintf(tc_label, sizeof(tc_label), "TELECOMMAND  TC port :%u", d->tc_port);
    draw_section(16, tc_label);
    attr_set_pair(CP_DIM, false);
    mvprintw(17, 2, "[p] CMD_PING    [s] CMD_SAFE_MODE    [n] CMD_NOMINAL    [q] Quit");
    attrset(A_NORMAL);

    /* Bottom border */
    draw_section(LINES - 1, "");

    refresh();
}

/* ── Main ────────────────────────────────────────────────────────────────────── */

int main(int argc, char *argv[])
{
    memset(&G, 0, sizeof(G));
    G.running = 1;
    pthread_mutex_init(&G.mu, NULL);

    strncpy(G.d.sc_ip, argc > 1 ? argv[1] : DEFAULT_SC_IP,
            sizeof(G.d.sc_ip) - 1);
    G.d.tm_port = (argc > 2) ? (uint16_t)atoi(argv[2]) : DEFAULT_TM_PORT;
    G.d.tc_port = (argc > 3) ? (uint16_t)atoi(argv[3]) : DEFAULT_TC_PORT;
    snprintf(G.d.status_msg, sizeof(G.d.status_msg), "Connecting...");

    setup_signals();

    /* ncurses initialisation */
    initscr();
    cbreak();
    noecho();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);   /* non-blocking getch() */
    curs_set(0);
    set_escdelay(25);

    if (has_colors()) {
        start_color();
        use_default_colors();
        init_pair(CP_TITLE,    COLOR_WHITE,  COLOR_BLUE);
        init_pair(CP_LABEL,    COLOR_CYAN,   -1);
        init_pair(CP_OK,       COLOR_GREEN,  -1);
        init_pair(CP_WARN,     COLOR_YELLOW, -1);
        init_pair(CP_ERR,      COLOR_RED,    -1);
        init_pair(CP_SPECTRUM, COLOR_GREEN,  -1);
        init_pair(CP_DIM,      COLOR_WHITE,  -1);
    }

    /* Start the RX thread before entering the UI loop */
    pthread_t rx_tid;
    pthread_create(&rx_tid, NULL, rx_thread, NULL);

    /* ── UI loop ── */
    while (G.running) {
        int ch = getch();
        switch (ch) {
            case 'q': case 'Q':
                G.running = 0;
                break;
            case 'p':
                send_tc(0x01);   /* CMD_PING      */
                break;
            case 's':
                send_tc(0x02);   /* CMD_SAFE_MODE */
                break;
            case 'n':
                send_tc(0x03);   /* CMD_NOMINAL   */
                break;
            default:
                break;
        }

        /* Snapshot shared state while holding the lock as briefly as possible */
        gs_data_t snap;
        pthread_mutex_lock(&G.mu);
        snap = G.d;
        pthread_mutex_unlock(&G.mu);

        ui_draw(&snap);

        struct timespec ts = {
            .tv_sec  = 0,
            .tv_nsec = (long)UI_REFRESH_MS * 1000000L,
        };
        nanosleep(&ts, NULL);
    }

    G.running = 0;
    pthread_join(rx_tid, NULL);
    endwin();

    pthread_mutex_destroy(&G.mu);
    printf("Session ended.  Packets received: %llu  CRC errors: %llu\n",
           (unsigned long long)G.d.pkts_rx,
           (unsigned long long)G.d.crc_errors);
    return 0;
}
