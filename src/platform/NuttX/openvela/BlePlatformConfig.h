/*
 *
 *    Copyright (c) 2020 Project CHIP Authors
 *
 *    Licensed under the Apache License, Version 2.0 (the "License");
 *    you may not use this file except in compliance with the License.
 *    You may obtain a copy of the License at
 *
 *        http://www.apache.org/licenses/LICENSE-2.0
 *
 *    Unless required by applicable law or agreed to in writing, software
 *    distributed under the License is distributed on an "AS IS" BASIS,
 *    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *    See the License for the specific language governing permissions and
 *    limitations under the License.
 */

/**
 *    @file
 *          Platform-specific configuration overrides for the CHIP BLE
 *          Layer on NuttX boards that run the zblue Bluetooth host.
 *
 */

#pragma once

/* zblue's connection object.  Only forward declared: this header is included
 * by the generic BLE layer, which must not drag in the Bluetooth host headers
 * (and their CONFIG_* requirements) everywhere.
 */
#ifdef __cplusplus
extern "C" {
#endif
struct bt_conn;
#ifdef __cplusplus
}
#endif

// ==================== Platform Adaptations ====================
#define BLE_CONNECTION_OBJECT struct bt_conn *
#define BLE_CONNECTION_UNINITIALIZED nullptr

// ========== Platform-specific Configuration Overrides =========

/* none so far */
