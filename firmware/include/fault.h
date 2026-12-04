/**
 * @file fault.h
 * @brief 硬件故障现场记录
 */
#ifndef FAULT_H
#define FAULT_H

#include <stdint.h>

typedef struct {
    uint32_t magic;
    uint32_t count;
    uint32_t pc;
    uint32_t lr;
    uint32_t psr;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t mmfar;
    uint32_t bfar;
    uint32_t exc_return;
} fault_info_t;

const volatile fault_info_t *fault_get(void);
void fault_clear(void);

#endif /* FAULT_H */
