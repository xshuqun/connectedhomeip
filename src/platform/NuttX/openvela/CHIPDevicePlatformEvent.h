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
 *          Defines platform-specific event types and data for the chip
 *          Device Layer on Linux platforms.
 */

#pragma once

#include <platform/CHIPDeviceEvent.h>
#include <system/SystemPacketBuffer.h>

namespace chip {
namespace DeviceLayer {

namespace DeviceEventType {

/**
 * Enumerates Linux platform-specific event types that are visible to the application.
 */
enum PublicPlatformSpecificEventTypes
{
    /* None currently defined */
};

/**
 * Enumerates Linux platform-specific event types that are internal to the chip Device Layer.
 */
enum InternalPlatformSpecificEventTypes
{
    kPlatformLinuxEvent = kRange_InternalPlatformSpecific,
    kPlatformLinuxBLECentralConnected,
    kPlatformLinuxBLECentralConnectFailed,
    kPlatformLinuxBLEWriteComplete,
    kPlatformLinuxBLESubscribeOpComplete,
    kPlatformLinuxBLEIndicationReceived,
    kPlatformLinuxBLEC1WriteEvent,
    kPlatformLinuxBLEOutOfBuffersEvent,
    kPlatformLinuxBLEPeripheralRegisterAppComplete,
    kPlatformLinuxBLEPeripheralAdvStartComplete,
    kPlatformLinuxBLEPeripheralAdvStopComplete,
    kPlatformLinuxBLEPeripheralAdvReleased,

    /* Events of the zblue (Zephyr host) CHIPoBLE implementation, see
     * zblue/BLEManagerImpl.cpp.  They carry the connection object, because on
     * this host every GATT callback is per connection.
     */
    kPlatformNuttxBleConnected,
    kPlatformNuttxBleDisconnected,
    kPlatformNuttxBleCCCWrite,
    kPlatformNuttxBleC1WriteEvent,
    kPlatformNuttxBleC2IndDoneEvent,
    kPlatformNuttxBleOutOfBuffersEvent,
};

} // namespace DeviceEventType

struct BleConnEventType
{
    BLE_CONNECTION_OBJECT BtConn;
    uint8_t HciResult;
};

struct BleCCCWriteEventType
{
    BLE_CONNECTION_OBJECT BtConn;
    uint16_t Value;
};

struct BleC1WriteEventType
{
    BLE_CONNECTION_OBJECT BtConn;
    chip::System::PacketBuffer * Data;
};

struct BleC2IndDoneEventType
{
    BLE_CONNECTION_OBJECT BtConn;
    uint8_t Result;
};

/**
 * Represents platform-specific event information for Linux platforms.
 */
struct ChipDevicePlatformEvent
{
    union
    {
        /* The zblue (NuttX) CHIPoBLE events. */
        BleConnEventType BleConnEvent;
        BleCCCWriteEventType BleCCCWriteEvent;
        BleC1WriteEventType BleC1WriteEvent;
        BleC2IndDoneEventType BleC2IndDoneEvent;

        struct
        {
            BLE_CONNECTION_OBJECT mConnection;
        } BLECentralConnected;
        struct
        {
            CHIP_ERROR mError;
        } BLECentralConnectFailed;
        struct
        {
            BLE_CONNECTION_OBJECT mConnection;
        } BLEWriteComplete;
        struct
        {
            BLE_CONNECTION_OBJECT mConnection;
            bool mIsSubscribed;
        } BLESubscribeOpComplete;
        struct
        {
            BLE_CONNECTION_OBJECT mConnection;
            chip::System::PacketBuffer * mData;
        } BLEIndicationReceived;
        struct
        {
            CHIP_ERROR mError;
        } BLEPeripheralRegisterAppComplete;
        struct
        {
            CHIP_ERROR mError;
        } BLEPeripheralAdvStartComplete;
        struct
        {
            CHIP_ERROR mError;
        } BLEPeripheralAdvStopComplete;
    };
};

} // namespace DeviceLayer
} // namespace chip
