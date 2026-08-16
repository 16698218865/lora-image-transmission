#ifndef __BASE64_H
#define __BASE64_H

#include <stdint.h>

extern const char b64_table[];

uint32_t base64_encode(const uint8_t *input, uint32_t input_len, char *output);
uint32_t base64_decode(const char *input, uint32_t input_len, uint8_t *output);

#endif
