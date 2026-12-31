#pragma once
#include <d6x/original.h>
#define D6Q_EXT_LOADS UINT32_C(0x44365132)
/* Ordered forces and torques under one world lock. stride == sizeof(D6OChange).
 * done must not alias the array. Zero count is valid with null changes.
 * On domain error done reports the applied prefix (first failing item excluded).
 * On disconnect only confirmed packets are counted. Destroy the world. Never replay. */
typedef struct D6QApiV2 {
    uint32_t version,size;
    D6Status (*apply)(D6XHandle world,const D6OChange* changes,uint32_t stride,uint32_t count,uint32_t* done);
} D6QApiV2;
