/*
 * test_ccsds.c — basic encode/decode round-trip smoke test
 */

#include "ccsds.h"

#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <time.h>

static void test_roundtrip_tm(void)
{
    printf("[test] TM round-trip (housekeeping, secondary header)\n");

    /* Fake housekeeping payload: temperature (float), voltage (float) */
    float payload[2] = { 23.5f, 3.31f };

    ccsds_secondary_hdr_t shdr = {
        .coarse_time  = (uint32_t)time(NULL),
        .fine_time    = 0,
        .subsystem_id = 0x01,
        .reserved     = 0,
    };

    uint8_t buf[256];
    int len = ccsds_encode(buf, sizeof(buf),
                           CCSDS_TYPE_TM, APID_HOUSEKEEPING, 42,
                           &shdr,
                           (uint8_t *)payload, sizeof(payload));

    printf("  Encoded %d bytes\n", len);
    assert(len > 0);

    ccsds_packet_t pkt;
    ccsds_status_t rc = ccsds_decode(buf, (size_t)len, &pkt);
    assert(rc == CCSDS_OK);

    assert(pkt.type             == CCSDS_TYPE_TM);
    assert(pkt.apid             == APID_HOUSEKEEPING);
    assert(pkt.seq_count        == 42);
    assert(pkt.has_secondary_hdr == true);
    assert(pkt.crc_valid        == true);
    assert(pkt.user_data_len    == sizeof(payload));

    float decoded[2];
    memcpy(decoded, pkt.user_data, sizeof(decoded));
    assert(decoded[0] == payload[0]);
    assert(decoded[1] == payload[1]);

    ccsds_dump(&pkt);
    printf("  PASS\n\n");
}

static void test_roundtrip_tc(void)
{
    printf("[test] TC round-trip (command, no secondary header)\n");

    /* Minimal telecommand: 1-byte command code */
    uint8_t cmd_code = 0xA1;

    uint8_t buf[64];
    int len = ccsds_encode(buf, sizeof(buf),
                           CCSDS_TYPE_TC, APID_COMMAND, 1,
                           NULL,   /* no secondary header */
                           &cmd_code, 1);

    printf("  Encoded %d bytes\n", len);
    assert(len > 0);

    ccsds_packet_t pkt;
    ccsds_status_t rc = ccsds_decode(buf, (size_t)len, &pkt);
    assert(rc == CCSDS_OK);

    assert(pkt.type              == CCSDS_TYPE_TC);
    assert(pkt.apid              == APID_COMMAND);
    assert(pkt.has_secondary_hdr == false);
    assert(pkt.crc_valid         == true);
    assert(pkt.user_data_len     == 1);
    assert(pkt.user_data[0]      == cmd_code);

    ccsds_dump(&pkt);
    printf("  PASS\n\n");
}

static void test_crc_corruption(void)
{
    printf("[test] CRC corruption detected\n");

    uint8_t payload[] = { 0xDE, 0xAD, 0xBE, 0xEF };
    uint8_t buf[64];
    int len = ccsds_encode(buf, sizeof(buf),
                           CCSDS_TYPE_TM, APID_PAYLOAD, 7,
                           NULL, payload, sizeof(payload));
    assert(len > 0);

    /* Flip a bit in the middle of the packet */
    buf[len / 2] ^= 0xFF;

    ccsds_packet_t pkt;
    ccsds_status_t rc = ccsds_decode(buf, (size_t)len, &pkt);
    assert(rc == CCSDS_ERR_CRC_FAIL);
    assert(pkt.crc_valid == false);

    printf("  CRC correctly rejected corrupted packet\n");
    printf("  PASS\n\n");
}

static void test_buf_too_small(void)
{
    printf("[test] Buffer-too-small guard\n");

    uint8_t payload[] = { 1, 2, 3 };
    uint8_t tiny[4];  /* way too small for a valid packet */
    int len = ccsds_encode(tiny, sizeof(tiny),
                           CCSDS_TYPE_TM, APID_HOUSEKEEPING, 0,
                           NULL, payload, sizeof(payload));
    assert(len == CCSDS_ERR_BUF_TOO_SMALL);
    printf("  PASS\n\n");
}

int main(void)
{
    test_roundtrip_tm();
    test_roundtrip_tc();
    test_crc_corruption();
    test_buf_too_small();

    printf("All tests passed.\n");
    return 0;
}
