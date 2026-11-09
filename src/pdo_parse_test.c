#include "pdo_parse.h"

#include <stdio.h>
#include <string.h>

static int expect_closed(const char *name, const char *hex, int want)
{
    uint8_t buf[64];
    lc402_entry_t entries[16];
    size_t n = 0;
    int got;
    int i;

    for (i = 0; hex[i] && hex[i + 1] && n < sizeof buf; i += 2) {
        unsigned byte = 0;
        if (sscanf(hex + i, "%2x", &byte) != 1) {
            fprintf(stderr, "%s: bad hex\n", name);
            return 1;
        }
        buf[n++] = (uint8_t)byte;
    }
    got = lc402_parse_fixed_blob(buf, n, entries, 16);
    if (got != want) {
        fprintf(stderr, "%s: got %d entries, want %d\n", name, got, want);
        return 1;
    }
    return 0;
}

static int expect_entry(const char *name, const char *hex, int nth,
                        uint16_t index, uint8_t bits)
{
    uint8_t buf[64];
    lc402_entry_t entries[16];
    size_t n = 0;
    int got;
    int i;

    for (i = 0; hex[i] && hex[i + 1] && n < sizeof buf; i += 2) {
        unsigned byte = 0;
        sscanf(hex + i, "%2x", &byte);
        buf[n++] = (uint8_t)byte;
    }
    got = lc402_parse_fixed_blob(buf, n, entries, 16);
    if (got < nth || entries[nth].index != index || entries[nth].bit_len != bits) {
        fprintf(stderr, "%s: entry %d mismatch (got %d entries)\n", name, nth, got);
        return 1;
    }
    return 0;
}

int main(void)
{
    int failed = 0;
    const char *rx1702 = "00001000406020007a601000b86010";
    const char *rx1705 = "00001000406020007a602000ff601000b8601000e06010";
    const char *tx1b04 = "000010001000416020006460100077601000b9602000ba602000bc6020";
    const char *rx1701 = "00001000406020001000b860";
    const char *rx1703 = "00001000406020007a602000ff601000b8";
    const char *tx1b01 = "000010001000416020001000776020001000b9602000ba602000bc60";
    const char *tx1b03 = "0000000010000000100041602000000064600000100077601000b9602000ba6020";

    failed += expect_closed("1702", rx1702, 3);
    failed += expect_entry("1702", rx1702, 0, 0x6040, 16);
    failed += expect_entry("1702", rx1702, 1, 0x607A, 32);
    failed += expect_entry("1702", rx1702, 2, 0x60B8, 16);
    failed += expect_closed("1705", rx1705, 5);
    failed += expect_entry("1705", rx1705, 2, 0x60FF, 32);
    failed += expect_entry("1705", rx1705, 4, 0x60E0, 16);
    failed += expect_closed("1B04", tx1b04, 6);
    failed += expect_entry("1B04", tx1b04, 0, 0x6041, 16);
    failed += expect_entry("1B04", tx1b04, 1, 0x6064, 32);
    failed += expect_entry("1B04", tx1b04, 2, 0x6077, 16);
    failed += expect_closed("1701", rx1701, -1);
    failed += expect_closed("1703", rx1703, -1);
    failed += expect_closed("1B01", tx1b01, -1);
    failed += expect_closed("1B03", tx1b03, -1);
    if (lc402_program_pdo_index(0x1702) != 0x1600
        || lc402_program_pdo_index(0x1705) != 0x1600
        || lc402_program_pdo_index(0x1B04) != 0x1A00
        || lc402_program_pdo_index(0x1600) != 0x1600
        || lc402_program_pdo_index(0x1A00) != 0x1A00) {
        fprintf(stderr, "program index mismatch\n");
        failed += 1;
    }
    if (failed) {
        fprintf(stderr, "%d checks failed\n", failed);
        return 1;
    }
    printf("pdo parse ok\n");
    return 0;
}
