#include "byte_convert.h"
#include <string.h>

/* Big-Endian byte array (float_len * 4 bytes) -> float array (float_len elements) */
void u8_to_float(const uint8_t *req, float *des, uint32_t float_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < float_len; i++)
  {
    uint32_t u32 = (((uint32_t)req[i * 4U]      << 24) |
                    ((uint32_t)req[i * 4U + 1U] << 16) |
                    ((uint32_t)req[i * 4U + 2U] <<  8) |
                    ((uint32_t)req[i * 4U + 3U]));
    memcpy(&des[i], &u32, sizeof(float));
  }
}

/* Big-Endian byte array (int_len * 4 bytes) -> int32_t array (int_len elements) */
void u8_to_int(const uint8_t *req, int32_t *des, uint32_t int_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < int_len; i++)
  {
    uint32_t u32 = (((uint32_t)req[i * 4U]      << 24) |
                    ((uint32_t)req[i * 4U + 1U] << 16) |
                    ((uint32_t)req[i * 4U + 2U] <<  8) |
                    ((uint32_t)req[i * 4U + 3U]));
    int32_t val = 0;
    memcpy(&val, &u32, sizeof(int32_t));
    des[i] = val;
  }
}

/* float array (float_len elements) -> Big-Endian byte array (float_len * 4 bytes) */
void float_to_u8(const float *req, uint8_t *des, uint32_t float_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < float_len; i++)
  {
    uint32_t val = 0U;
    memcpy(&val, &req[i], sizeof(uint32_t));
    des[i * 4U     ] = (uint8_t)((val >> 24) & 0xFFU);
    des[i * 4U + 1U] = (uint8_t)((val >> 16) & 0xFFU);
    des[i * 4U + 2U] = (uint8_t)((val >>  8) & 0xFFU);
    des[i * 4U + 3U] = (uint8_t)( val        & 0xFFU);
  }
}

/* int32_t array (int_len elements) -> Big-Endian byte array (int_len * 4 bytes) */
void int_to_u8(const int32_t *req, uint8_t *des, uint32_t int_len)
{
  if ((req == NULL) || (des == NULL))
  {
    return;
  }
  for (uint32_t i = 0U; i < int_len; i++)
  {
    uint32_t val = (uint32_t)req[i];
    des[i * 4U     ] = (uint8_t)((val >> 24) & 0xFFU);
    des[i * 4U + 1U] = (uint8_t)((val >> 16) & 0xFFU);
    des[i * 4U + 2U] = (uint8_t)((val >>  8) & 0xFFU);
    des[i * 4U + 3U] = (uint8_t)( val        & 0xFFU);
  }
}