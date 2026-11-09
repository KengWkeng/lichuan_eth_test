#include "pdo_parse.h"

int lc402_mapping_entry(uint32_t word, lc402_entry_t *out)
{
    uint8_t bit_len = (uint8_t)(word & 0xFFu);
    uint8_t sub = (uint8_t)((word >> 8) & 0xFFu);
    uint16_t index = (uint16_t)((word >> 16) & 0xFFFFu);

    if (bit_len != 8 && bit_len != 16 && bit_len != 32) {
        return 0;
    }
    if (sub > 1) {
        return 0;
    }
    if (index < 0x6000 || index > 0x60FF) {
        return 0;
    }
    if (out) {
        out->index = index;
        out->subindex = sub;
        out->bit_len = bit_len;
        out->name[0] = '\0';
    }
    return 1;
}

static int word_at(const uint8_t *bytes, size_t len, size_t pos, lc402_entry_t *out)
{
    uint32_t word;

    if (pos + 4 > len) {
        return 0;
    }
    word = (uint32_t)bytes[pos]
        | ((uint32_t)bytes[pos + 1] << 8)
        | ((uint32_t)bytes[pos + 2] << 16)
        | ((uint32_t)bytes[pos + 3] << 24);
    return lc402_mapping_entry(word, out);
}

int lc402_parse_fixed_blob(const uint8_t *bytes, size_t len, lc402_entry_t *out, int cap)
{
    size_t pos = 0;
    int count = 0;
    lc402_entry_t entry;

    if (!bytes || !out || cap <= 0) {
        return -1;
    }
    if (len >= 2 && bytes[0] == 0 && bytes[1] == 0) {
        pos = 2;
    }
    if (pos + 6 <= len && word_at(bytes, len, pos + 2, &entry)) {
        unsigned lead = (unsigned)bytes[pos] | ((unsigned)bytes[pos + 1] << 8);
        if (lead == entry.bit_len) {
            pos += 2;
        }
    }
    while (word_at(bytes, len, pos, &entry)) {
        if (count >= cap) {
            return -1;
        }
        out[count++] = entry;
        pos += 4;
    }
    if (count > 0 && pos + 1 == len && bytes[pos] == out[count - 1].bit_len) {
        pos += 1;
    }
    if (count == 0 || pos != len) {
        return -1;
    }
    return count;
}

uint16_t lc402_program_pdo_index(uint16_t index)
{
    if (index >= 0x1700 && index <= 0x17FF) {
        return 0x1600;
    }
    if (index >= 0x1B00 && index <= 0x1BFF) {
        return 0x1A00;
    }
    return index;
}
