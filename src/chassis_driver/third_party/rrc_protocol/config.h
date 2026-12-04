/**
 * @file config.h
 * @brief 占位 shim: 让固件的 protocol.h 可以原样在主机上编译。
 *
 * protocol.h 里 `#include "config.h"` 只需要 COMM_FRAME_MAX_PAYLOAD,
 * 所以这里只放这一个宏。protocol.h / protocol.c 必须保持与固件**逐字节相同**,
 * 用 scripts/check_protocol_sync.sh 校验。
 */
#ifndef RRC_PROTOCOL_SHIM_CONFIG_H
#define RRC_PROTOCOL_SHIM_CONFIG_H

#define COMM_FRAME_MAX_PAYLOAD 128

#endif /* RRC_PROTOCOL_SHIM_CONFIG_H */