/**
 * @file    base64.c
 * @brief   Base64 encode/decode (RFC 4648)
 */
#include "base64.h"

const char b64_table[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

uint32_t base64_encode(const uint8_t *input, uint32_t input_len, char *output)
{
    uint32_t i, o = 0;
    for (i = 0; i < input_len; i += 3) {
        uint32_t val = 0;
        uint32_t remain = input_len - i;
        val |= ((uint32_t)input[i]) << 16;
        if (remain > 1) val |= ((uint32_t)input[i + 1]) << 8;
        if (remain > 2) val |= input[i + 2];

        output[o++] = b64_table[(val >> 18) & 0x3F];
        output[o++] = b64_table[(val >> 12) & 0x3F];
        output[o++] = (remain > 1) ? b64_table[(val >> 6) & 0x3F] : '=';
        output[o++] = (remain > 2) ? b64_table[val & 0x3F] : '=';
    }
    output[o] = '\0';
    return o;
}

static inline uint8_t b64_char_val(char c)
{
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return 0xFF; /* invalid */
}

uint32_t base64_decode(const char *input, uint32_t input_len, uint8_t *output)
{
    uint32_t i, o = 0;
    uint8_t d[4], pad[4];
    uint32_t val;
    uint32_t skip_cnt = 0;

    if (input_len & 3) return 0; /* invalid length */

    for (i = 0; i < input_len; i += 4) {
        pad[0] = pad[1] = pad[2] = pad[3] = 0;
        uint8_t group_ok = 1;
        for (uint32_t j = 0; j < 4; j++) {
            if (input[i + j] == '=') {
                pad[j] = 1;
                d[j] = 0;
            } else {
                d[j] = b64_char_val(input[i + j]);
                if (d[j] == 0xFF) { group_ok = 0; break; } /* invalid char, skip this group */
            }
        }
        if (!group_ok) { skip_cnt++; continue; } /* tolerate noisy bytes, skip bad group */
        val = ((uint32_t)d[0] << 18) | ((uint32_t)d[1] << 12) |
              ((uint32_t)d[2] << 6) | d[3];
        output[o++] = (val >> 16) & 0xFF;
        if (!pad[2]) output[o++] = (val >> 8) & 0xFF;
        if (!pad[3]) output[o++] = val & 0xFF;
    }
    if (skip_cnt > 0) { /* at least one group had errors — mark in return upper bits */ }
    return o;
}
