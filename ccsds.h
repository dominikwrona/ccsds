/*
 * ccsds.h — CCSDS Space Packet Protocol (CCSDS 133.0-B-2)
 *
 * Layout of the 6-byte Primary Header (big-endian on the wire):
 *
 *  Bits  15-13 : Packet Version Number  (3)  — always 0b000
 *  Bit      12 : Packet Type            (1)  — 0=TM, 1=TC
 *  Bit      11 : Secondary Header Flag  (1)  — 1=present
 *  Bits  10- 0 : APID                  (11)
 *  Bits  15-14 : Sequence Flags         (2)  — 0b11=unsegmented
 *  Bits  13- 0 : Packet Sequence Count (14)
 *  Bits  15- 0 : Packet Data Length    (16)  — octets in Data Field minus 1
 *
 * Packet Data Field:
 *   [Secondary Header (optional)] [User Data] [CRC-16/CCITT-FALSE (2 bytes)]
 *
 * Secondary Header used here (8 bytes):
 *   Coarse Time : uint32_t  — seconds since J2000 (2000-01-01 12:00 TAI)
 *   Fine Time   : uint16_t  — sub-second ticks (1/65536 s)
 *   Sub-system  : uint8_t   — originating sub-system ID
 *   Reserved    : uint8_t
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ── Constants ─────────────────────────────────────────────────────────────── */

#define CCSDS_VERSION               0u
#define CCSDS_PRIMARY_HDR_LEN       6u
#define CCSDS_SECONDARY_HDR_LEN     8u
#define CCSDS_CRC_LEN               2u
#define CCSDS_MAX_PACKET_LEN        65542u  /* primary hdr + 65536 data bytes */

/* Sequence flag values */
#define CCSDS_SEQ_CONTINUATION      0x0u
#define CCSDS_SEQ_FIRST             0x1u
#define CCSDS_SEQ_LAST              0x2u
#define CCSDS_SEQ_UNSEGMENTED       0x3u

/* Packet type */
#define CCSDS_TYPE_TM               0u     /* telemetry  */
#define CCSDS_TYPE_TC               1u     /* telecommand */

/* Well-known APIDs for this demo */
#define APID_HOUSEKEEPING           0x001u  /* temperature, voltage, etc.  */
#define APID_ATTITUDE               0x002u  /* attitude / orientation data */
#define APID_PAYLOAD                0x003u  /* science / payload data      */
#define APID_COMMAND                0x100u  /* ground→spacecraft TC        */
#define APID_IDLE                   0x7FFu  /* CCSDS idle packet           */

/******************************************************
 ── Primary Header ────────────────────────────────────────────────────────── 
The Space Packet Primary Header consists of four fields - the packet version number (3 bits),
the packet identification field (13 bits), the packet sequence control field (16 bits),
and the packet data length field (16bits). 
Version number: 000 for version 1
Packet Identifiaction field:
    Packet type: 1 bit - 0 for telemetry (reporting), 1 for telecommand (requesting)
    Secondary Header: 1 bit -> set if secondary header is present
    Application Process Identifier: 11 bits 0 unique identifier for process using the protocol
                        All values are available aside from all 1's -> reserved for Idle Packets
*******************************************************/

typedef struct __attribute__((packed)) {
    uint16_t version_type_shf_apid;   /* VVV T S AAAAAAAAAAA */
    uint16_t seq_flags_count;          /* FF CCCCCCCCCCCCCC  */
    uint16_t data_length;              /* length of Data Field - 1 */
} ccsds_primary_hdr_t;

/* ── Secondary Header (time + sub-system) ──────────────────────────────────── */

typedef struct __attribute__((packed)) {
    uint32_t coarse_time;   /* seconds since J2000 */
    uint16_t fine_time;     /* sub-second (1/65536 s units) */
    uint8_t  subsystem_id;
    uint8_t  reserved;
} ccsds_secondary_hdr_t;

/* ── Full decoded packet (in-memory representation) ────────────────────────── */

typedef struct {
    /* Decoded primary header fields */
    uint8_t  version;
    uint8_t  type;           /* CCSDS_TYPE_TM / CCSDS_TYPE_TC */
    bool     has_secondary_hdr;
    uint16_t apid;
    uint8_t  seq_flags;
    uint16_t seq_count;
    uint16_t data_length;    /* raw field value (actual bytes = data_length + 1) */

    /* Decoded secondary header (valid when has_secondary_hdr == true) */
    ccsds_secondary_hdr_t secondary_hdr;

    /* Pointer into caller-owned buffer; does NOT include CRC bytes */
    const uint8_t *user_data;
    uint16_t       user_data_len;

    /* CRC extracted from the packet */
    uint16_t crc_received;
    bool     crc_valid;
} ccsds_packet_t;

/* ── Return codes ───────────────────────────────────────────────────────────── */

typedef enum {
    CCSDS_OK              =  0,
    CCSDS_ERR_BUF_TOO_SMALL  = -1,   /* output buffer insufficient        */
    CCSDS_ERR_BAD_VERSION    = -2,   /* version != 0                      */
    CCSDS_ERR_BAD_LENGTH     = -3,   /* data_length field inconsistent    */
    CCSDS_ERR_CRC_FAIL       = -4,   /* CRC mismatch                      */
    CCSDS_ERR_NULL_PTR       = -5,
} ccsds_status_t;

/* ── CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, no reflection) ───────────
 *
 * This is the variant mandated by CCSDS 132.0-B-3 for TC frames and widely
 * used for Space Packets in practice.
 */
uint16_t ccsds_crc16(const uint8_t *data, size_t len);

/* ── Primary-header field accessors (work on raw big-endian bytes) ─────────── */

static inline uint8_t  ccsds_hdr_version(const ccsds_primary_hdr_t *h) {
    return (uint8_t)((h->version_type_shf_apid >> 13) & 0x7);
}
static inline uint8_t  ccsds_hdr_type(const ccsds_primary_hdr_t *h) {
    return (uint8_t)((h->version_type_shf_apid >> 12) & 0x1);
}
static inline bool     ccsds_hdr_has_shf(const ccsds_primary_hdr_t *h) {
    return (h->version_type_shf_apid >> 11) & 0x1;
}
static inline uint16_t ccsds_hdr_apid(const ccsds_primary_hdr_t *h) {
    return h->version_type_shf_apid & 0x07FFu;
}
static inline uint8_t  ccsds_hdr_seq_flags(const ccsds_primary_hdr_t *h) {
    return (uint8_t)((h->seq_flags_count >> 14) & 0x3);
}
static inline uint16_t ccsds_hdr_seq_count(const ccsds_primary_hdr_t *h) {
    return h->seq_flags_count & 0x3FFFu;
}

/* ── Encoder ────────────────────────────────────────────────────────────────
 *
 * Build a complete Space Packet into `buf` (big-endian, CRC appended).
 *
 * Parameters
 *   buf          : output buffer
 *   buf_len      : capacity of buf
 *   type         : CCSDS_TYPE_TM or CCSDS_TYPE_TC
 *   apid         : 11-bit APID
 *   seq_count    : 14-bit sequence counter (caller manages per-APID counter)
 *   shdr         : secondary header to include, or NULL to omit
 *   user_data    : application data bytes, or NULL if none
 *   user_data_len: length of user_data
 *
 * Returns
 *   > 0  : total bytes written into buf (primary hdr + data field + CRC)
 *   < 0  : ccsds_status_t error code
 */
int ccsds_encode(uint8_t *buf, size_t buf_len,
                 uint8_t type, uint16_t apid, uint16_t seq_count,
                 const ccsds_secondary_hdr_t *shdr,
                 const uint8_t *user_data, uint16_t user_data_len);

/* ── Decoder ────────────────────────────────────────────────────────────────
 *
 * Parse `buf` (at least `buf_len` bytes) as a single Space Packet.
 * Fields are written into `*pkt`; pkt->user_data points into buf (zero-copy).
 *
 * Returns CCSDS_OK or a negative error code.
 * CRC mismatch sets pkt->crc_valid = false but still returns CCSDS_ERR_CRC_FAIL
 * so the caller can choose to accept or reject the packet.
 */
ccsds_status_t ccsds_decode(const uint8_t *buf, size_t buf_len,
                             ccsds_packet_t *pkt);

/* ── Helpers ─────────────────────────────────────────────────────────────── */

/* Minimum wire size for a packet with the given user-data length. */
static inline size_t ccsds_packet_wire_len(bool has_shdr, uint16_t user_data_len) {
    return CCSDS_PRIMARY_HDR_LEN
         + (has_shdr ? CCSDS_SECONDARY_HDR_LEN : 0u)
         + user_data_len
         + CCSDS_CRC_LEN;
}

/* Total wire length decoded from an already-parsed primary header. */
static inline size_t ccsds_total_len_from_hdr(const ccsds_primary_hdr_t *h) {
    /* data_length field = (Data Field octets) - 1 */
    return CCSDS_PRIMARY_HDR_LEN + (size_t)(h->data_length) + 1u;
}

/* Pretty-print a decoded packet to stdout (for debugging). */
void ccsds_dump(const ccsds_packet_t *pkt);
