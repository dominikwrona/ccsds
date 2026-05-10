/*
 * ccsds.c — encoder / decoder implementation for ccsds.h
 */

#include "ccsds.h"

#include <string.h>
#include <stdio.h>
#include <arpa/inet.h>   /* htons / ntohs — big-endian wire format */

/* ── CRC-16/CCITT-FALSE ─────────────────────────────────────────────────────
 *
 * Poly 0x1021, initial value 0xFFFF, no input/output reflection.
 * We use a table-driven approach for speed.
 */

static const uint16_t crc16_table[256] = {
    0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
    0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
    0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
    0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
    0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
    0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
    0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
    0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
    0x4864,0x5845,0x6826,0x7807,0x08E0,0x18C1,0x28A2,0x3883,
    0xC96C,0xD94D,0xE92E,0xF90F,0x89E8,0x99C9,0xA9AA,0xB98B,
    0x5A55,0x4A74,0x7A17,0x6A36,0x1AD1,0x0AF0,0x3A93,0x2AB2,
    0xDB5D,0xCB7C,0xFB1F,0xEB3E,0x9BD9,0x8BF8,0xBB9B,0xABBA,
    0x6C66,0x7C47,0x4C24,0x5C05,0x2CE2,0x3CC3,0x0CA0,0x1C81,
    0xED6E,0xFD4F,0xCD2C,0xDD0D,0xADEA,0xBDCB,0x8DA8,0x9D89,
    0x7E57,0x6E76,0x5E15,0x4E34,0x3ED3,0x2EF2,0x1E91,0x0EB0,
    0xFF5F,0xEF7E,0xDF1D,0xCF3C,0xBFDB,0xAFFA,0x9F99,0x8FB8,
    0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
    0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
    0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
    0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
    0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
    0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
    0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
    0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
    0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
    0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
    0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
    0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
    0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
    0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
    0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
    0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0,
};

uint16_t ccsds_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)((crc << 8) ^ crc16_table[(crc >> 8) ^ data[i]]);
    }
    return crc;
}

/* ── Internal helpers ───────────────────────────────────────────────────────── */

/* Write a big-endian uint16 into buf at offset, advance offset. */
static inline void put_u16_be(uint8_t *buf, size_t *off, uint16_t v)
{
    buf[(*off)++] = (uint8_t)(v >> 8);
    buf[(*off)++] = (uint8_t)(v & 0xFF);
}

/* Write a big-endian uint32 into buf at offset, advance offset. */
static inline void put_u32_be(uint8_t *buf, size_t *off, uint32_t v)
{
    buf[(*off)++] = (uint8_t)(v >> 24);
    buf[(*off)++] = (uint8_t)(v >> 16);
    buf[(*off)++] = (uint8_t)(v >>  8);
    buf[(*off)++] = (uint8_t)(v & 0xFF);
}

static inline uint16_t get_u16_be(const uint8_t *buf, size_t *off)
{
    uint16_t v = (uint16_t)(buf[*off] << 8) | buf[*off + 1];
    *off += 2;
    return v;
}

static inline uint32_t get_u32_be(const uint8_t *buf, size_t *off)
{
    uint32_t v = ((uint32_t)buf[*off]     << 24)
               | ((uint32_t)buf[*off + 1] << 16)
               | ((uint32_t)buf[*off + 2] <<  8)
               |  (uint32_t)buf[*off + 3];
    *off += 4;
    return v;
}

/* ── Encoder ────────────────────────────────────────────────────────────────── */

int ccsds_encode(uint8_t *buf, size_t buf_len,
                 uint8_t type, uint16_t apid, uint16_t seq_count,
                 const ccsds_secondary_hdr_t *shdr,
                 const uint8_t *user_data, uint16_t user_data_len)
{
    if (!buf) return CCSDS_ERR_NULL_PTR;

    bool has_shdr = (shdr != NULL);

    /* Data Field = secondary header + user data + CRC */
    size_t data_field_len = (has_shdr ? CCSDS_SECONDARY_HDR_LEN : 0u)
                          + user_data_len
                          + CCSDS_CRC_LEN;

    /* data_length field = Data Field octets - 1  (CCSDS 133.0-B-2 §4.1.3.5) */
    if (data_field_len == 0 || data_field_len > 65536u)
        return CCSDS_ERR_BAD_LENGTH;
    uint16_t data_length_field = (uint16_t)(data_field_len - 1u);

    size_t total = CCSDS_PRIMARY_HDR_LEN + data_field_len;
    if (total > buf_len) return CCSDS_ERR_BUF_TOO_SMALL;

    size_t off = 0;

    /* ── Primary Header ── */
    uint16_t word0 = (uint16_t)(
        (CCSDS_VERSION          << 13) |
        ((type          & 0x1)  << 12) |
        ((has_shdr ? 1u : 0u)   << 11) |
        (apid           & 0x07FFu)
    );
    uint16_t word1 = (uint16_t)(
        ((CCSDS_SEQ_UNSEGMENTED & 0x3u) << 14) |
        (seq_count & 0x3FFFu)
    );

    put_u16_be(buf, &off, word0);
    put_u16_be(buf, &off, word1);
    put_u16_be(buf, &off, data_length_field);

    /* ── Secondary Header ── */
    if (has_shdr) {
        put_u32_be(buf, &off, shdr->coarse_time);
        put_u16_be(buf, &off, shdr->fine_time);
        buf[off++] = shdr->subsystem_id;
        buf[off++] = shdr->reserved;
    }

    /* ── User Data ── */
    if (user_data && user_data_len > 0) {
        memcpy(buf + off, user_data, user_data_len);
        off += user_data_len;
    }

    /* ── CRC (covers everything up to but not including the CRC bytes) ── */
    uint16_t crc = ccsds_crc16(buf, off);
    put_u16_be(buf, &off, crc);

    return (int)off;
}

/* ── Decoder ────────────────────────────────────────────────────────────────── */

ccsds_status_t ccsds_decode(const uint8_t *buf, size_t buf_len,
                             ccsds_packet_t *pkt)
{
    if (!buf || !pkt) return CCSDS_ERR_NULL_PTR;
    if (buf_len < CCSDS_PRIMARY_HDR_LEN) return CCSDS_ERR_BAD_LENGTH;

    size_t off = 0;
    memset(pkt, 0, sizeof(*pkt));

    /* ── Primary Header ── */
    uint16_t word0 = get_u16_be(buf, &off);
    uint16_t word1 = get_u16_be(buf, &off);
    uint16_t data_length_field = get_u16_be(buf, &off);

    pkt->version          = (word0 >> 13) & 0x7;
    pkt->type             = (word0 >> 12) & 0x1;
    pkt->has_secondary_hdr = (bool)((word0 >> 11) & 0x1);
    pkt->apid             = word0 & 0x07FFu;
    pkt->seq_flags        = (word1 >> 14) & 0x3;
    pkt->seq_count        = word1 & 0x3FFFu;
    pkt->data_length      = data_length_field;

    if (pkt->version != CCSDS_VERSION) return CCSDS_ERR_BAD_VERSION;

    /* Total expected wire length */
    size_t expected_total = CCSDS_PRIMARY_HDR_LEN + (size_t)data_length_field + 1u;
    if (buf_len < expected_total) return CCSDS_ERR_BAD_LENGTH;

    /* ── Secondary Header ── */
    if (pkt->has_secondary_hdr) {
        if (expected_total < CCSDS_PRIMARY_HDR_LEN + CCSDS_SECONDARY_HDR_LEN)
            return CCSDS_ERR_BAD_LENGTH;
        pkt->secondary_hdr.coarse_time  = get_u32_be(buf, &off);
        pkt->secondary_hdr.fine_time    = get_u16_be(buf, &off);
        pkt->secondary_hdr.subsystem_id = buf[off++];
        pkt->secondary_hdr.reserved     = buf[off++];
    }

    /* ── CRC extraction and verification ── */
    /* CRC covers all bytes before the final 2 CRC bytes */
    size_t crc_pos = expected_total - CCSDS_CRC_LEN;
    uint16_t crc_calc = ccsds_crc16(buf, crc_pos);
    size_t tmp_off = crc_pos;
    pkt->crc_received = get_u16_be(buf, &tmp_off);
    pkt->crc_valid    = (crc_calc == pkt->crc_received);

    /* ── User Data ── */
    pkt->user_data     = buf + off;
    size_t user_end    = crc_pos;           /* stop before CRC */
    pkt->user_data_len = (off < user_end) ? (uint16_t)(user_end - off) : 0u;

    return pkt->crc_valid ? CCSDS_OK : CCSDS_ERR_CRC_FAIL;
}

/* ── Debug dump ─────────────────────────────────────────────────────────────── */

void ccsds_dump(const ccsds_packet_t *pkt)
{
    if (!pkt) return;

    static const char *seq_flag_str[] = { "CONT", "FIRST", "LAST", "UNSEG" };
    static const char *type_str[]     = { "TM", "TC" };

    printf("=== CCSDS Packet ===\n");
    printf("  Version   : %u\n",     pkt->version);
    printf("  Type      : %s\n",     type_str[pkt->type & 1]);
    printf("  APID      : 0x%03X\n", pkt->apid);
    printf("  Seq Flags : %s\n",     seq_flag_str[pkt->seq_flags & 3]);
    printf("  Seq Count : %u\n",     pkt->seq_count);
    printf("  Data Len  : %u (field value, actual = %u bytes)\n",
           pkt->data_length, pkt->data_length + 1u);
    printf("  CRC       : 0x%04X [%s]\n",
           pkt->crc_received, pkt->crc_valid ? "OK" : "FAIL");

    if (pkt->has_secondary_hdr) {
        printf("  --- Secondary Header ---\n");
        printf("  Coarse T  : %u s\n",    pkt->secondary_hdr.coarse_time);
        printf("  Fine T    : %u ticks\n", pkt->secondary_hdr.fine_time);
        printf("  Subsystem : 0x%02X\n",   pkt->secondary_hdr.subsystem_id);
    }

    printf("  User Data : %u bytes", pkt->user_data_len);
    if (pkt->user_data_len > 0) {
        printf(" [");
        size_t show = pkt->user_data_len < 16 ? pkt->user_data_len : 16;
        for (size_t i = 0; i < show; i++)
            printf("%02X ", pkt->user_data[i]);
        if (pkt->user_data_len > 16) printf("...");
        printf("]");
    }
    printf("\n");
}
