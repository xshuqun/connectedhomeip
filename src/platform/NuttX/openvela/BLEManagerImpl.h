/*
 *
 *    Copyright (c) 2020-2026 Project CHIP Authors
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
 *          Provides an implementation of the BLEManager singleton object
 *          for NuttX boards that run the zblue Bluetooth host.
 *
 *          Ported from src/platform/Zephyr/BLEManagerImpl.h.  The GAP/GATT
 *          calls are the Zephyr ones because zblue is the Zephyr Bluetooth
 *          host (3.0.1) ported to NuttX; everything else stays the NuttX
 *          device layer.
 */

#pragma once

#if CHIP_DEVICE_CONFIG_ENABLE_CHIPOBLE

/* CONFIG_BT_MAX_CONN and friends come from the NuttX configuration, and have
 * to be visible before the zblue headers: their structures are sized from
 * those macros (BT_GATT_CCC_MAX, for one).
 */
#include <nuttx/config.h>

#include <bluetooth/bluetooth.h>
#include <bluetooth/conn.h>
#include <bluetooth/gatt.h>

#include <lib/support/BitFlags.h>

namespace chip {
namespace DeviceLayer {
namespace Internal {

using namespace chip::Ble;

/**
 * Concrete implementation of the BLEManager singleton object for NuttX with
 * the zblue (Zephyr) Bluetooth host.
 */
class BLEManagerImpl final : public BLEManager, private BleLayer, private BlePlatformDelegate, private BleApplicationDelegate
{
    // Allow the BLEManager interface class to delegate method calls to
    // the implementation methods provided by this class.
    friend BLEManager;

private:
    // ===== Members that implement the BLEManager internal interface.

    CHIP_ERROR _Init(void);
    void _Shutdown();
    bool _IsAdvertisingEnabled(void);
    CHIP_ERROR _SetAdvertisingEnabled(bool val);
    bool _IsAdvertising(void);
    CHIP_ERROR _SetAdvertisingMode(BLEAdvertisingMode mode);
    CHIP_ERROR _GetDeviceName(char * buf, size_t bufSize);
    CHIP_ERROR _SetDeviceName(const char * deviceName);
    uint16_t _NumConnections(void);
    void _OnPlatformEvent(const ChipDeviceEvent * event);
    BleLayer * _GetBleLayer(void);

    // ===== Members that implement virtual methods on BlePlatformDelegate.

    CHIP_ERROR SubscribeCharacteristic(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId,
                                       const ChipBleUUID * charId) override;
    CHIP_ERROR UnsubscribeCharacteristic(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId,
                                         const ChipBleUUID * charId) override;
    CHIP_ERROR CloseConnection(BLE_CONNECTION_OBJECT conId) override;
    uint16_t GetMTU(BLE_CONNECTION_OBJECT conId) const override;
    CHIP_ERROR SendIndication(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId, const ChipBleUUID * charId,
                              PacketBufferHandle pBuf) override;
    CHIP_ERROR SendWriteRequest(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId, const ChipBleUUID * charId,
                                PacketBufferHandle pBuf) override;

    // ===== Members that implement virtual methods on BleApplicationDelegate.

    void NotifyChipConnectionClosed(BLE_CONNECTION_OBJECT conId) override;

    // ===== Private members reserved for use by this class only.

    enum class Flags : uint16_t
    {
        kAsyncInitCompleted          = 0x0001, /**< One-time asynchronous initialization actions have been performed. */
        kAdvertisingEnabled          = 0x0002, /**< The application has enabled CHIPoBLE advertising. */
        kFastAdvertisingEnabled      = 0x0004, /**< The application has enabled fast advertising. */
        kAdvertising                 = 0x0008, /**< The system is currently CHIPoBLE advertising. */
        kAdvertisingRefreshNeeded    = 0x0010, /**< The advertising parameters changed, restart when convenient. */
        kChipoBleGattServiceRegister = 0x0020, /**< The CHIPoBLE GATT service is registered with the host. */
    };

    BitFlags<Flags> mFlags;
    CHIPoBLEServiceMode mServiceMode;
    uint16_t mMatterConnNum;
    bool mSubscribedConns[CONFIG_BT_MAX_CONN];
    bt_gatt_indicate_params mIndicateParams[CONFIG_BT_MAX_CONN];
    struct bt_conn_cb mConnCallbacks;

    void DriveBLEState(void);
    CHIP_ERROR PrepareAdvertisingData(void);
    CHIP_ERROR StartAdvertising(void);
    CHIP_ERROR StopAdvertising(void);
    CHIP_ERROR RegisterGattService(void);
    CHIP_ERROR UnregisterGattService(void);
    CHIP_ERROR HandleGAPConnect(const ChipDeviceEvent * event);
    CHIP_ERROR HandleGAPDisconnect(const ChipDeviceEvent * event);
    CHIP_ERROR HandleRXCharWrite(const ChipDeviceEvent * event);
    CHIP_ERROR HandleTXCharCCCDWrite(const ChipDeviceEvent * event);
    CHIP_ERROR HandleTXCharComplete(const ChipDeviceEvent * event);
    bool IsSubscribed(struct bt_conn * conn);
    bool SetSubscribed(struct bt_conn * conn);
    bool UnsetSubscribed(struct bt_conn * conn);

    static void DriveBLEState(intptr_t arg);
    static void HandleSlowBLEAdvertisementInterval(System::Layer * layer, void * param);

    // Below callbacks run from the Bluetooth host context.
    static void HandleTXIndicated(struct bt_conn * conn, bt_gatt_indicate_params * params, uint8_t err);
    static void HandleConnect(struct bt_conn * conn, uint8_t err);
    static void HandleDisconnect(struct bt_conn * conn, uint8_t reason);

    // ===== Members for internal use by the following friends.

    friend BLEManager & BLEMgr(void);
    friend BLEManagerImpl & BLEMgrImpl(void);

    static BLEManagerImpl sInstance;

public:
    // Below callbacks are public in order to be visible from the global scope.
    static ssize_t HandleRXWrite(struct bt_conn * conn, const struct bt_gatt_attr * attr, const void * buf, uint16_t len,
                                 uint16_t offset, uint8_t flags);
    static ssize_t HandleTXCCCWrite(struct bt_conn * conn, const struct bt_gatt_attr * attr, uint16_t value);

    /* The application harness this platform reuses (examples/platform/linux,
     * pulled in by config/nuttx/chip-gn) selects a BlueZ adapter at startup.
     * The call is part of that harness, not of the BLEManager interface, so it
     * has to exist here too; there is one controller and no adapter to pick,
     * hence nothing to do.
     */
    CHIP_ERROR ConfigureBle(uint32_t aAdapterId, bool aIsCentral);
};

/**
 * Returns a reference to the public interface of the BLEManager singleton object.
 */
inline BLEManager & BLEMgr(void)
{
    return BLEManagerImpl::sInstance;
}

/**
 * Returns a reference to the platform-specific BLEManager implementation.
 */
inline BLEManagerImpl & BLEMgrImpl(void)
{
    return BLEManagerImpl::sInstance;
}

inline BleLayer * BLEManagerImpl::_GetBleLayer(void)
{
    return this;
}

inline bool BLEManagerImpl::_IsAdvertisingEnabled(void)
{
    return mFlags.Has(Flags::kAdvertisingEnabled);
}

inline bool BLEManagerImpl::_IsAdvertising(void)
{
    return mFlags.Has(Flags::kAdvertising);
}

} // namespace Internal
} // namespace DeviceLayer
} // namespace chip

#endif // CHIP_DEVICE_CONFIG_ENABLE_CHIPOBLE
