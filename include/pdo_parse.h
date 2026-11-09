#ifndef LC402_PDO_PARSE_H
#define LC402_PDO_PARSE_H

#include "lc402_ipc.h"

#include <stddef.h>
#include <stdint.h>

/* Little-endian mapping word: bit 31..16 index, 15..8 subindex, 7..0 bit length.
   Accepts 8/16/32-bit objects in 0x6000..0x60FF, subindex 0 or 1. */
int lc402_mapping_entry(uint32_t word, lc402_entry_t *out);

/* Fixed groups on this drive are not a uint32 per subindex.
   The blob is the raw subindex bytes in order. A group is kept only when the
   bytes close: optional leading 0x0000, one optional length prefix that
   matches the next mapping word, then mapping words, then one optional trailing
   byte equal to the last bit length. Returns the entry count, or -1. */
int lc402_parse_fixed_blob(const uint8_t *bytes, size_t len,
                           lc402_entry_t *out, int cap);

/* 0x1700..0x17FF and 0x1B00..0x1BFF are read-only. Their entries are programmed
   into the writable objects 0x1600 and 0x1A00. Other indexes are unchanged. */
uint16_t lc402_program_pdo_index(uint16_t index);

#endif
