#ifndef USER_BYTE_CONVERT_H
#define USER_BYTE_CONVERT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void u8_to_float(const uint8_t *req, float *des, uint32_t float_len);
void u8_to_int(const uint8_t *req, int32_t *des, uint32_t int_len);
void float_to_u8(const float *req, uint8_t *des, uint32_t float_len);
void int_to_u8(const int32_t *req, uint8_t *des, uint32_t int_len);

#ifdef __cplusplus
}
#endif

#endif /* USER_BYTE_CONVERT_H */