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
 *          Ported from src/platform/Zephyr/BLEManagerImpl.cpp, which is the
 *          same code path: zblue is the Zephyr Bluetooth host (3.0.1) ported
 *          to NuttX, so bt_conn / bt_gatt / bt_le_adv are the interfaces that
 *          both sides speak.  What is left out here is what the Zephyr
 *          version needs for targets this port does not build for: extended
 *          advertising, the advertising arbiter (several Zephyr targets share
 *          one controller), and bond/settings persistence.
 *
 *          This port is peripheral only, so the central half of the
 *          BlePlatformDelegate (scan, connect, subscribe, write) is not
 *          implemented.
 */

#include <platform/internal/CHIPDeviceLayerInternal.h>

#if CHIP_DEVICE_CONFIG_ENABLE_CHIPOBLE

#include <platform/internal/BLEManager.h>

#include <ble/Ble.h>
#include <lib/support/CHIPMemString.h>
#include <lib/support/CodeUtils.h>
#include <lib/support/SafeInt.h>
#include <lib/support/logging/CHIPLogging.h>
#include <platform/ConfigurationManager.h>
#include <platform/ConnectivityManager.h>
#include <platform_port.h>
#include <system/SystemError.h>

#include <cstring>
#include <utility>

#include <pthread.h>
#include <semaphore.h>

using namespace ::chip;
using namespace ::chip::Ble;

namespace chip {
namespace DeviceLayer {
namespace Internal {

namespace {

constexpr uint8_t kAdvertisingFlags = BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR;

/* zblue reports failures as the usual negative errno values.  CHIP's
 * System::MapErrorZephyr() is exactly this, but it only exists when the CHIP
 * system layer itself is built for Zephyr (__ZEPHYR__); here only the
 * Bluetooth host is Zephyr's, so map the error locally.
 */
inline CHIP_ERROR MapBleError(int err)
{
    return err == 0 ? CHIP_NO_ERROR : CHIP_ERROR_POSIX(-err);
}

/* CHIPoBLE service: 0xFFF6 (16-bit) carrying two 128-bit characteristics,
 * C1 (RX, write) and C2 (TX, indicate).
 */
bt_uuid_16 UUID16_CHIPoBLEService = BT_UUID_INIT_16(0xFFF6);

const bt_uuid_128 UUID128_CHIPoBLEChar_RX =
    BT_UUID_INIT_128(0x11, 0x9D, 0x9F, 0x42, 0x9C, 0x4F, 0x9F, 0x95, 0x59, 0x45, 0x3D, 0x26, 0xF5, 0x2E, 0xEE, 0x18);
const bt_uuid_128 UUID128_CHIPoBLEChar_TX =
    BT_UUID_INIT_128(0x12, 0x9D, 0x9F, 0x42, 0x9C, 0x4F, 0x9F, 0x95, 0x59, 0x45, 0x3D, 0x26, 0xF5, 0x2E, 0xEE, 0x18);

/* The Zephyr 3.0 `_bt_gatt_ccc' flavour of the CCC descriptor, with the write
 * callback zblue 3.0.1 provides for it (bt_gatt_ccc_managed_user_data and the
 * matching BT_GATT_CCC_MANAGED_USER_DATA_INIT arrived later).
 */
_bt_gatt_ccc CHIPoBLEChar_TX_CCC = BT_GATT_CCC_INITIALIZER(nullptr, BLEManagerImpl::HandleTXCCCWrite, nullptr);

// clang-format off

bt_gatt_attr sChipoBleAttributes[] = {
    BT_GATT_PRIMARY_SERVICE(&UUID16_CHIPoBLEService.uuid),
        BT_GATT_CHARACTERISTIC(&UUID128_CHIPoBLEChar_RX.uuid,
                               BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                               BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
                               nullptr, BLEManagerImpl::HandleRXWrite, nullptr),
        BT_GATT_CHARACTERISTIC(&UUID128_CHIPoBLEChar_TX.uuid,
                               BT_GATT_CHRC_INDICATE,
                               BT_GATT_PERM_NONE,
                               nullptr, nullptr, nullptr),
        BT_GATT_CCC_MANAGED(&CHIPoBLEChar_TX_CCC, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
};

bt_gatt_service sChipoBleService = BT_GATT_SERVICE(sChipoBleAttributes);

// clang-format on

/* The TX characteristic *declaration*: bt_gatt_indicate() accepts a
 * characteristic and resolves the value handle (and hence the CCC) itself.
 */
constexpr int kCHIPoBLE_TX_Char_AttributeIndex = 3;

/* Service data of the advertisement: the CHIPoBLE 16-bit UUID followed by the
 * device identification info (opcode, discriminator, VID, PID, flags).
 */
struct ServiceData
{
    uint8_t uuid[2];
    ChipBLEDeviceIdentificationInfo deviceIdInfo;
} __attribute__((packed));

static_assert(sizeof(ServiceData) == 10, "Unexpected size of BLE advertising data!");

ServiceData sServiceData;
bt_data sAdvertisingData[2];
bt_data sScanResponseData[1];
size_t sScanResponseDataLen = 0;

/* -------------------------------------------------------------------------
 * Bridge from the Bluetooth host's threads to the CHIP event loop.
 *
 * zblue runs its host on NuttX *kernel* threads (port/kernel/thread.c), and a
 * kernel thread gets a task group of its own -- hence a descriptor table of its
 * own.  CHIP's POSIX platform layer wakes its event loop by writing a byte to a
 * pipe (System::WakeEvent::Notify), so a ChipDeviceEvent posted straight from a
 * Bluetooth callback fails with EBADF and the loop stays asleep:
 *
 *   CHIP:CSL: System wake event notify failed: ... OS Error 0x02000009
 *
 * (seen on hardware: the commissioner connected and subscribed, then waited
 * forever for a response that only the never-woken loop could send).
 *
 * So the callbacks do not post CHIP events themselves.  They push a record here
 * -- a mutex and an unnamed semaphore, neither of which needs a descriptor, so
 * they work from any task group -- and the bridge thread below, a pthread that
 * _Init() creates in the application's task group, turns the records into
 * ChipDeviceEvents in the context CHIP expects.
 * ------------------------------------------------------------------------- */

struct HostEvent
{
    /* DeviceEventType values are 16 bits: the platform-specific range starts at
     * kRange_InternalPlatformSpecific (0x4000), so these events live at 0x400C
     * and up.  A uint8_t here truncates them to 0x0C, they fall through the
     * switch in HostEventThread(), and every GATT callback is silently dropped.
     */
    uint16_t type; /**< DeviceEventType value */
    struct bt_conn * conn;
    uint16_t value;
    chip::System::PacketBuffer * data;
};

constexpr size_t kHostEventQueueSize = 8;

HostEvent sHostEvents[kHostEventQueueSize];
size_t sHostEventHead = 0;
size_t sHostEventTail = 0;

sem_t sHostEventSem;
pthread_mutex_t sHostEventLock = PTHREAD_MUTEX_INITIALIZER;

bool QueueHostEvent(uint16_t type, struct bt_conn * conn, uint16_t value, chip::System::PacketBuffer * data)
{
    bool queued = false;

    pthread_mutex_lock(&sHostEventLock);
    {
        size_t next = (sHostEventHead + 1) % kHostEventQueueSize;

        if (next != sHostEventTail)
        {
            sHostEvents[sHostEventHead] = HostEvent{ type, conn, value, data };
            sHostEventHead              = next;
            queued                      = true;
        }
    }
    pthread_mutex_unlock(&sHostEventLock);

    if (queued)
    {
        sem_post(&sHostEventSem);
    }

    return queued;
}

bool DequeueHostEvent(HostEvent & hostEvent)
{
    bool have = false;

    pthread_mutex_lock(&sHostEventLock);
    {
        if (sHostEventTail != sHostEventHead)
        {
            hostEvent       = sHostEvents[sHostEventTail];
            sHostEventTail  = (sHostEventTail + 1) % kHostEventQueueSize;
            have            = true;
        }
    }
    pthread_mutex_unlock(&sHostEventLock);

    return have;
}

void * HostEventThread(void * arg)
{
    (void) arg;

    for (;;)
    {
        if (sem_wait(&sHostEventSem) != 0)
        {
            continue;
        }

        HostEvent hostEvent;

        if (!DequeueHostEvent(hostEvent))
        {
            continue;
        }

        ChipDeviceEvent event = {};

        switch (hostEvent.type)
        {
        case DeviceEventType::kPlatformNuttxBleConnected:
        case DeviceEventType::kPlatformNuttxBleDisconnected:
            event.Type                            = hostEvent.type;
            event.Platform.BleConnEvent.BtConn    = hostEvent.conn;
            event.Platform.BleConnEvent.HciResult = static_cast<uint8_t>(hostEvent.value);
            break;

        case DeviceEventType::kPlatformNuttxBleCCCWrite:
            event.Type                             = hostEvent.type;
            event.Platform.BleCCCWriteEvent.BtConn = hostEvent.conn;
            event.Platform.BleCCCWriteEvent.Value  = hostEvent.value;
            break;

        case DeviceEventType::kPlatformNuttxBleC1WriteEvent:
            event.Type                            = hostEvent.type;
            event.Platform.BleC1WriteEvent.BtConn = hostEvent.conn;
            event.Platform.BleC1WriteEvent.Data   = hostEvent.data;
            break;

        case DeviceEventType::kPlatformNuttxBleC2IndDoneEvent:
            event.Type                              = hostEvent.type;
            event.Platform.BleC2IndDoneEvent.BtConn = hostEvent.conn;
            event.Platform.BleC2IndDoneEvent.Result = static_cast<uint8_t>(hostEvent.value);
            break;

        case DeviceEventType::kPlatformNuttxBleOutOfBuffersEvent:
            event.Type = hostEvent.type;
            break;

        default:
            /* Should not happen; log instead of silently swallowing the record
             * (which would also leak the connection reference). */
            ChipLogError(DeviceLayer, "CHIPoBLE: dropping unknown host event type 0x%04x", hostEvent.type);
            if (hostEvent.data != nullptr)
            {
                chip::System::PacketBufferHandle::Adopt(hostEvent.data);
            }
            if (hostEvent.conn != nullptr)
            {
                bt_conn_unref(hostEvent.conn);
            }
            continue;
        }

        PlatformMgr().PostEventOrDie(&event);
    }

    return nullptr;
}

} // namespace

BLEManagerImpl BLEManagerImpl::sInstance;

CHIP_ERROR BLEManagerImpl::_Init()
{
    mServiceMode = ConnectivityManager::kCHIPoBLEServiceMode_Enabled;
    mFlags.ClearAll().Set(Flags::kAdvertisingEnabled, CHIP_DEVICE_CONFIG_CHIPOBLE_ENABLE_ADVERTISING_AUTOSTART);
    mFlags.Set(Flags::kFastAdvertisingEnabled, true);
    mMatterConnNum = 0;

    ChipLogProgress(DeviceLayer, "CHIPoBLE init: service mode enabled, advertising autostart=%d",
                    static_cast<int>(CHIP_DEVICE_CONFIG_CHIPOBLE_ENABLE_ADVERTISING_AUTOSTART));

    memset(mSubscribedConns, 0, sizeof(mSubscribedConns));
    memset(mIndicateParams, 0, sizeof(mIndicateParams));

    memset(&mConnCallbacks, 0, sizeof(mConnCallbacks));
    mConnCallbacks.connected    = HandleConnect;
    mConnCallbacks.disconnected = HandleDisconnect;
    bt_conn_cb_register(&mConnCallbacks);

    // Start the bridge that carries Bluetooth callbacks into the CHIP event
    // loop; see the comment on QueueHostEvent() for why they cannot post
    // directly.
    {
        pthread_attr_t attr;
        pthread_t tid;

        VerifyOrReturnError(sem_init(&sHostEventSem, 0, 0) == 0, CHIP_ERROR_POSIX(errno));

        pthread_attr_init(&attr);
        pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
        pthread_attr_setstacksize(&attr, 2048);

        int threadErr = pthread_create(&tid, &attr, HostEventThread, nullptr);
        pthread_attr_destroy(&attr);

        ChipLogProgress(DeviceLayer, "CHIPoBLE init: host event bridge -> %d", threadErr);
        VerifyOrReturnError(threadErr == 0, CHIP_ERROR_POSIX(threadErr));
    }

    // Initialize the CHIP BleLayer.
    CHIP_ERROR err = BleLayer::Init(this, this, &DeviceLayer::SystemLayer());
    ChipLogProgress(DeviceLayer, "CHIPoBLE init: BleLayer::Init -> %" CHIP_ERROR_FORMAT, err.Format());
    ReturnErrorOnFailure(err);

    TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);

    return CHIP_NO_ERROR;
}

void BLEManagerImpl::_Shutdown()
{
    TEMPORARY_RETURN_IGNORED StopAdvertising();
    TEMPORARY_RETURN_IGNORED UnregisterGattService();

    // zblue 3.0.1 has no bt_conn_cb_unregister(): the callbacks stay
    // registered, which is harmless because the manager never goes away.
    bt_disable();
}

void BLEManagerImpl::DriveBLEState(intptr_t arg)
{
    BLEMgrImpl().DriveBLEState();
}

void BLEManagerImpl::DriveBLEState()
{
    CHIP_ERROR err = CHIP_NO_ERROR;

    // Perform any initialization actions that must occur after the CHIP task is running.
    if (!mFlags.Has(Flags::kAsyncInitCompleted))
    {
        mFlags.Set(Flags::kAsyncInitCompleted);
    }

    ChipLogProgress(DeviceLayer,
                    "CHIPoBLE drive: service mode=%d advertising enabled=%d advertising=%d refresh=%d connections=%u",
                    static_cast<int>(mServiceMode), static_cast<int>(mFlags.Has(Flags::kAdvertisingEnabled)),
                    static_cast<int>(mFlags.Has(Flags::kAdvertising)),
                    static_cast<int>(mFlags.Has(Flags::kAdvertisingRefreshNeeded)),
                    static_cast<unsigned>(NumConnections()));

    // If the application has enabled CHIPoBLE and BLE advertising...
    if (mServiceMode == ConnectivityManager::kCHIPoBLEServiceMode_Enabled && mFlags.Has(Flags::kAdvertisingEnabled)
#if CHIP_DEVICE_CONFIG_CHIPOBLE_SINGLE_CONNECTION
        // and no connections are active...
        && (NumConnections() == 0)
#endif
    )
    {
        // Start/re-start advertising if not already advertising, or if the
        // advertising state needs to be refreshed.
        if (!mFlags.Has(Flags::kAdvertising) || mFlags.Has(Flags::kAdvertisingRefreshNeeded))
        {
            mFlags.Clear(Flags::kAdvertisingRefreshNeeded);
            err = StartAdvertising();
            if (err != CHIP_NO_ERROR)
            {
                // Keep the CHIPoBLE service mode enabled to allow advertising retries.
                ChipLogError(DeviceLayer, "Could not start CHIPoBLE advertising: %" CHIP_ERROR_FORMAT, err.Format());
                return;
            }
        }
    }
    else
    {
        if (mFlags.Has(Flags::kAdvertising))
        {
            err = StopAdvertising();
            if (err != CHIP_NO_ERROR)
            {
                ChipLogError(DeviceLayer, "Could not stop CHIPoBLE advertising: %" CHIP_ERROR_FORMAT, err.Format());
                return;
            }
        }

        // If no connections are active, also unregister the CHIPoBLE GATT service so it cannot be
        // discovered while the device is not commissionable.
        if (NumConnections() == 0 && mFlags.Has(Flags::kChipoBleGattServiceRegister))
        {
            TEMPORARY_RETURN_IGNORED UnregisterGattService();
        }
    }
}

CHIP_ERROR BLEManagerImpl::PrepareAdvertisingData()
{
    const char * name      = bt_get_name();
    const uint8_t nameSize = static_cast<uint8_t>(strlen(name));

    chip::Encoding::LittleEndian::Put16(sServiceData.uuid, UUID16_CHIPoBLEService.val);
    ReturnErrorOnFailure(ConfigurationMgr().GetBLEDeviceIdentificationInfo(sServiceData.deviceIdInfo));

    sAdvertisingData[0] = BT_DATA(BT_DATA_FLAGS, &kAdvertisingFlags, sizeof(kAdvertisingFlags));
    sAdvertisingData[1] = BT_DATA(BT_DATA_SVC_DATA16, &sServiceData, sizeof(sServiceData));

    sScanResponseData[0] = BT_DATA(BT_DATA_NAME_COMPLETE, name, nameSize);
    sScanResponseDataLen = nameSize ? 1 : 0;

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::RegisterGattService()
{
    if (!mFlags.Has(Flags::kChipoBleGattServiceRegister))
    {
        int err = bt_gatt_service_register(&sChipoBleService);
        if (err != 0)
        {
            ChipLogError(DeviceLayer, "Failed to register CHIPoBLE GATT service: %d", err);
        }

        VerifyOrReturnError(err == 0, MapBleError(err));
        mFlags.Set(Flags::kChipoBleGattServiceRegister);
        ChipLogProgress(DeviceLayer, "CHIPoBLE: 0xFFF6 service registered with the host");
    }

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::UnregisterGattService()
{
    if (mFlags.Has(Flags::kChipoBleGattServiceRegister))
    {
        int err = bt_gatt_service_unregister(&sChipoBleService);
        if (err != 0)
        {
            ChipLogError(DeviceLayer, "Failed to unregister CHIPoBLE GATT service: %d", err);
        }

        VerifyOrReturnError(err == 0, MapBleError(err));
        mFlags.Clear(Flags::kChipoBleGattServiceRegister);
    }

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::StartAdvertising()
{
    // Bring the Bluetooth host up: the platform port owns the stack bring-up
    // (readiness check, controller enable, identity reporting) and is
    // idempotent, so it is fine to call on every (re)start of advertising.
    int initErr = chip_platform_ble_init();
    ChipLogProgress(DeviceLayer, "CHIPoBLE: platform BLE bring-up -> %d", initErr);
    VerifyOrReturnError(initErr == 0, MapBleError(initErr));

    // A restart (new parameters, or after a connection went away) has to stop
    // whatever is running first: bt_le_adv_start() fails with -EALREADY.
    if (mFlags.Has(Flags::kAdvertising))
    {
        TEMPORARY_RETURN_IGNORED StopAdvertising();
    }

    CHIP_ERROR prepErr = PrepareAdvertisingData();
    ChipLogProgress(DeviceLayer, "CHIPoBLE: advertising data -> %" CHIP_ERROR_FORMAT
                                 ", discriminator=%u, VID=0x%04X, PID=0x%04X, flags=0x%02x",
                    prepErr.Format(), static_cast<unsigned>(sServiceData.deviceIdInfo.GetDeviceDiscriminator()),
                    static_cast<unsigned>(sServiceData.deviceIdInfo.GetVendorId()),
                    static_cast<unsigned>(sServiceData.deviceIdInfo.GetProductId()),
                    static_cast<unsigned>(sServiceData.deviceIdInfo.AdditionalDataFlag));
    ReturnErrorOnFailure(prepErr);

    // The GATT service has to be registered before advertising, or the
    // commissioner connects and finds nothing there.
    CHIP_ERROR gattErr = RegisterGattService();
    ChipLogProgress(DeviceLayer, "CHIPoBLE: GATT service registration -> %" CHIP_ERROR_FORMAT, gattErr.Format());
    ReturnErrorOnFailure(gattErr);

    /* BT_LE_ADV_CONN expands to a compound literal, which C++ makes a
     * temporary -- and a temporary's address cannot be taken for a call.  The
     * initializer form below fills a real object instead, with the same
     * parameters BT_LE_ADV_CONN carries.
     */
    struct bt_le_adv_param advParam =
        BT_LE_ADV_PARAM_INIT(BT_LE_ADV_OPT_CONNECTABLE, BT_GAP_ADV_FAST_INT_MIN_2, BT_GAP_ADV_FAST_INT_MAX_2, nullptr);

    int err = bt_le_adv_start(&advParam, sAdvertisingData, ARRAY_SIZE(sAdvertisingData),
                              sScanResponseDataLen ? sScanResponseData : nullptr, sScanResponseDataLen);
    ChipLogProgress(DeviceLayer, "CHIPoBLE: bt_le_adv_start() -> %d", err);
    VerifyOrReturnError(err == 0, MapBleError(err));

    if (!mFlags.Has(Flags::kAdvertising))
    {
        mFlags.Set(Flags::kAdvertising);
        ChipLogProgress(DeviceLayer, "CHIPoBLE advertising started");

        // Post a CHIPoBLEAdvertisingChange(Started) event.
        {
            ChipDeviceEvent advChange;
            advChange.Type                             = DeviceEventType::kCHIPoBLEAdvertisingChange;
            advChange.CHIPoBLEAdvertisingChange.Result = kActivity_Started;
            ReturnErrorOnFailure(PlatformMgr().PostEvent(&advChange));
        }

        if (mFlags.Has(Flags::kFastAdvertisingEnabled))
        {
            // Tell the application when the fast advertising phase is over.
            TEMPORARY_RETURN_IGNORED DeviceLayer::SystemLayer().StartTimer(
                System::Clock::Milliseconds32(CHIP_DEVICE_CONFIG_BLE_ADVERTISING_INTERVAL_CHANGE_TIME),
                HandleSlowBLEAdvertisementInterval, this);
        }
    }

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::StopAdvertising()
{
    if (mFlags.Has(Flags::kAdvertising))
    {
        int err = bt_le_adv_stop();
        if (err != 0)
        {
            ChipLogError(DeviceLayer, "Failed to stop CHIPoBLE advertising: %d", err);
        }

        mFlags.Clear(Flags::kAdvertising);
        mFlags.Set(Flags::kFastAdvertisingEnabled, true);
        DeviceLayer::SystemLayer().CancelTimer(HandleSlowBLEAdvertisementInterval, this);

        ChipLogProgress(DeviceLayer, "CHIPoBLE advertising stopped");

        // Post a CHIPoBLEAdvertisingChange(Stopped) event.
        {
            ChipDeviceEvent advChange;
            advChange.Type                             = DeviceEventType::kCHIPoBLEAdvertisingChange;
            advChange.CHIPoBLEAdvertisingChange.Result = kActivity_Stopped;
            ReturnErrorOnFailure(PlatformMgr().PostEvent(&advChange));
        }
    }
    else
    {
        ChipLogDetail(DeviceLayer, "CHIPoBLE advertising already stopped");
    }

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::_SetAdvertisingEnabled(bool val)
{
    ChipLogProgress(DeviceLayer, "CHIPoBLE advertising requested: %s", val ? "on" : "off");

    mFlags.Set(Flags::kAdvertisingEnabled, val);
    TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::_SetAdvertisingMode(BLEAdvertisingMode mode)
{
    switch (mode)
    {
    case BLEAdvertisingMode::kFastAdvertising:
        mFlags.Set(Flags::kFastAdvertisingEnabled, true);
        break;
    case BLEAdvertisingMode::kSlowAdvertising:
        mFlags.Set(Flags::kFastAdvertisingEnabled, false);
        break;
    default:
        return CHIP_ERROR_INVALID_ARGUMENT;
    }

    // BT_LE_ADV_CONN is the only parameter set this port advertises with, so
    // the mode only matters once advertising is restarted.
    mFlags.Set(Flags::kAdvertisingRefreshNeeded);
    TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::_GetDeviceName(char * buf, size_t bufSize)
{
    Platform::CopyString(buf, bufSize, bt_get_name());

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::_SetDeviceName(const char * deviceName)
{
    ChipLogDetail(DeviceLayer, "Device name set to: %s", deviceName);
    return MapBleError(bt_set_name(deviceName));
}

bool BLEManagerImpl::IsSubscribed(struct bt_conn * conn)
{
    return mSubscribedConns[bt_conn_index(conn)];
}

bool BLEManagerImpl::SetSubscribed(struct bt_conn * conn)
{
    uint8_t index           = bt_conn_index(conn);
    bool isSubscribed       = mSubscribedConns[index];
    mSubscribedConns[index] = true;

    // If we were not subscribed previously, increment the reference counter of the connection.
    if (!isSubscribed)
    {
        bt_conn_ref(conn);
    }

    return !isSubscribed;
}

bool BLEManagerImpl::UnsetSubscribed(struct bt_conn * conn)
{
    uint8_t index           = bt_conn_index(conn);
    bool isSubscribed       = mSubscribedConns[index];
    mSubscribedConns[index] = false;

    // If we were subscribed previously, decrement the reference counter of the connection.
    if (isSubscribed)
    {
        bt_conn_unref(conn);
    }

    return isSubscribed;
}

CHIP_ERROR BLEManagerImpl::HandleGAPConnect(const ChipDeviceEvent * event)
{
    const BleConnEventType * connEvent = &event->Platform.BleConnEvent;

    if (connEvent->HciResult == BT_HCI_ERR_SUCCESS)
    {
        ChipLogProgress(DeviceLayer, "BLE connection established (ConnId: 0x%02x)", bt_conn_index(connEvent->BtConn));
        mMatterConnNum++;
    }
    else
    {
        ChipLogError(DeviceLayer, "BLE connection failed (reason: 0x%02x)", connEvent->HciResult);
    }

    mFlags.Set(Flags::kAdvertisingRefreshNeeded);
    TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);

    bt_conn_unref(connEvent->BtConn);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::HandleGAPDisconnect(const ChipDeviceEvent * event)
{
    const BleConnEventType * connEvent = &event->Platform.BleConnEvent;

    ChipLogProgress(DeviceLayer, "BLE GAP connection terminated (reason 0x%02x)", connEvent->HciResult);

    if (mMatterConnNum > 0)
    {
        mMatterConnNum--;
    }

    // If indications were enabled for this connection, record that they are now disabled and
    // notify the BLE Layer of a disconnect.
    if (UnsetSubscribed(connEvent->BtConn))
    {
        CHIP_ERROR disconReason;
        switch (connEvent->HciResult)
        {
        case BT_HCI_ERR_REMOTE_USER_TERM_CONN:
            // Do not treat proper connection termination as an error and exit.
            VerifyOrExit(!ConfigurationMgr().IsFullyProvisioned(), );
            disconReason = BLE_ERROR_REMOTE_DEVICE_DISCONNECTED;
            break;
        case BT_HCI_ERR_LOCALHOST_TERM_CONN:
            disconReason = BLE_ERROR_APP_CLOSED_CONNECTION;
            break;
        default:
            disconReason = BLE_ERROR_CHIPOBLE_PROTOCOL_ABORT;
            break;
        }
        HandleConnectionError(connEvent->BtConn, disconReason);
    }

exit:
    bt_conn_unref(connEvent->BtConn);

    ChipDeviceEvent disconnectEvent;
    disconnectEvent.Type = DeviceEventType::kCHIPoBLEConnectionClosed;
    ReturnErrorOnFailure(PlatformMgr().PostEvent(&disconnectEvent));

    // Force a reconfiguration of advertising in case we switched to non-connectable mode when
    // the BLE connection was established.
    mFlags.Set(Flags::kAdvertisingRefreshNeeded);
    TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::HandleTXCharCCCDWrite(const ChipDeviceEvent * event)
{
    const BleCCCWriteEventType * writeEvent = &event->Platform.BleCCCWriteEvent;

    ChipLogProgress(DeviceLayer, "CHIPoBLE: ConnId 0x%02x, new CCCD value 0x%04x", bt_conn_index(writeEvent->BtConn),
                    writeEvent->Value);

    // If the client has requested to enable indications and if it is not yet subscribed
    if (writeEvent->Value == BT_GATT_CCC_INDICATE && SetSubscribed(writeEvent->BtConn))
    {
        // Alert the BLE layer that CHIPoBLE "subscribe" has been received and increment the bt_conn reference counter.
        HandleSubscribeReceived(writeEvent->BtConn, &CHIP_BLE_SVC_ID, &Ble::CHIP_BLE_CHAR_2_UUID);

        ChipLogProgress(DeviceLayer, "CHIPoBLE connection established (ConnId: 0x%02x, GATT MTU: %u)",
                        bt_conn_index(writeEvent->BtConn), GetMTU(writeEvent->BtConn));

        // Post a CHIPoBLEConnectionEstablished event to the DeviceLayer and the application.
        {
            ChipDeviceEvent conEstEvent;
            conEstEvent.Type = DeviceEventType::kCHIPoBLEConnectionEstablished;
            ReturnErrorOnFailure(PlatformMgr().PostEvent(&conEstEvent));
        }
    }
    else
    {
        if (UnsetSubscribed(writeEvent->BtConn))
        {
            HandleUnsubscribeReceived(writeEvent->BtConn, &CHIP_BLE_SVC_ID, &Ble::CHIP_BLE_CHAR_2_UUID);
        }
    }

    bt_conn_unref(writeEvent->BtConn);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::HandleRXCharWrite(const ChipDeviceEvent * event)
{
    const BleC1WriteEventType * c1WriteEvent = &event->Platform.BleC1WriteEvent;

    ChipLogProgress(DeviceLayer, "CHIPoBLE: write on C1 (ConnId 0x%02x, %u bytes)",
                    bt_conn_index(c1WriteEvent->BtConn),
                    static_cast<unsigned>(c1WriteEvent->Data ? c1WriteEvent->Data->DataLength() : 0));

    HandleWriteReceived(c1WriteEvent->BtConn, &CHIP_BLE_SVC_ID, &Ble::CHIP_BLE_CHAR_1_UUID,
                        PacketBufferHandle::Adopt(c1WriteEvent->Data));
    bt_conn_unref(c1WriteEvent->BtConn);

    return CHIP_NO_ERROR;
}

CHIP_ERROR BLEManagerImpl::HandleTXCharComplete(const ChipDeviceEvent * event)
{
    const BleC2IndDoneEventType * c2IndDoneEvent = &event->Platform.BleC2IndDoneEvent;

    ChipLogDetail(DeviceLayer, "Indication for CHIPoBLE TX characteristic done (ConnId 0x%02x, result 0x%02x)",
                  bt_conn_index(c2IndDoneEvent->BtConn), c2IndDoneEvent->Result);

    // Signal the BLE Layer that the outstanding indication is complete.
    HandleIndicationConfirmation(c2IndDoneEvent->BtConn, &CHIP_BLE_SVC_ID, &Ble::CHIP_BLE_CHAR_2_UUID);
    bt_conn_unref(c2IndDoneEvent->BtConn);

    return CHIP_NO_ERROR;
}

void BLEManagerImpl::HandleSlowBLEAdvertisementInterval(System::Layer * layer, void * param)
{
    // BT_LE_ADV_CONN is the only parameter set this port advertises with, so
    // there is nothing to restart -- but the fast phase is over.
    BLEMgrImpl().mFlags.Set(Flags::kFastAdvertisingEnabled, false);
    ChipLogProgress(DeviceLayer, "CHIPoBLE advertising mode changed to slow (interval unchanged)");
}

void BLEManagerImpl::_OnPlatformEvent(const ChipDeviceEvent * event)
{
    CHIP_ERROR err = CHIP_NO_ERROR;

    switch (event->Type)
    {
    case DeviceEventType::kPlatformNuttxBleConnected:
        err = HandleGAPConnect(event);
        break;

    case DeviceEventType::kPlatformNuttxBleDisconnected:
        err = HandleGAPDisconnect(event);
        break;

    case DeviceEventType::kPlatformNuttxBleCCCWrite:
        err = HandleTXCharCCCDWrite(event);
        break;

    case DeviceEventType::kPlatformNuttxBleC1WriteEvent:
        err = HandleRXCharWrite(event);
        break;

    case DeviceEventType::kPlatformNuttxBleC2IndDoneEvent:
        err = HandleTXCharComplete(event);
        break;

    default:
        break;
    }

    if (err != CHIP_NO_ERROR)
    {
        ChipLogError(DeviceLayer, "Disabling CHIPoBLE service due to error: %" CHIP_ERROR_FORMAT, err.Format());
        mServiceMode = ConnectivityManager::kCHIPoBLEServiceMode_Disabled;
        TEMPORARY_RETURN_IGNORED PlatformMgr().ScheduleWork(DriveBLEState, 0);
    }
}

uint16_t BLEManagerImpl::_NumConnections(void)
{
    return mMatterConnNum;
}

CHIP_ERROR BLEManagerImpl::CloseConnection(BLE_CONNECTION_OBJECT conId)
{
    ChipLogProgress(DeviceLayer, "Closing BLE GATT connection (ConnId %02x)", bt_conn_index(conId));
    return MapBleError(bt_conn_disconnect(conId, BT_HCI_ERR_REMOTE_USER_TERM_CONN));
}

uint16_t BLEManagerImpl::GetMTU(BLE_CONNECTION_OBJECT conId) const
{
    return bt_gatt_get_mtu(conId);
}

CHIP_ERROR BLEManagerImpl::SubscribeCharacteristic(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId,
                                                   const ChipBleUUID * charId)
{
    ChipLogDetail(DeviceLayer, "BLE central not implemented");
    return CHIP_ERROR_NOT_IMPLEMENTED;
}

CHIP_ERROR BLEManagerImpl::UnsubscribeCharacteristic(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId,
                                                     const ChipBleUUID * charId)
{
    ChipLogDetail(DeviceLayer, "BLE central not implemented");
    return CHIP_ERROR_NOT_IMPLEMENTED;
}

CHIP_ERROR BLEManagerImpl::SendIndication(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId, const ChipBleUUID * charId,
                                          PacketBufferHandle pBuf)
{
    CHIP_ERROR err                   = CHIP_NO_ERROR;
    uint8_t index                    = bt_conn_index(conId);
    bt_gatt_indicate_params * params = &mIndicateParams[index];
    int status                       = 0;

    VerifyOrExit(IsSubscribed(conId) == true, err = CHIP_ERROR_INVALID_ARGUMENT);

    ChipLogDetail(DeviceLayer, "Sending indication for CHIPoBLE TX characteristic (ConnId %02x, len %u)", index,
                  pBuf->DataLength());

    params->uuid = nullptr;
    params->attr = &sChipoBleAttributes[kCHIPoBLE_TX_Char_AttributeIndex];
    params->func = HandleTXIndicated;
    params->data = pBuf->Start();
    VerifyOrExit(CanCastTo<uint16_t>(pBuf->DataLength()), err = CHIP_ERROR_MESSAGE_TOO_LONG);
    params->len = static_cast<uint16_t>(pBuf->DataLength());

    status = bt_gatt_indicate(conId, params);
    VerifyOrExit(status == 0, err = MapBleError(status));

exit:
    return err;
}

CHIP_ERROR BLEManagerImpl::SendWriteRequest(BLE_CONNECTION_OBJECT conId, const ChipBleUUID * svcId, const ChipBleUUID * charId,
                                            PacketBufferHandle pBuf)
{
    ChipLogDetail(DeviceLayer, "BLE central not implemented");
    return CHIP_ERROR_NOT_IMPLEMENTED;
}

void BLEManagerImpl::NotifyChipConnectionClosed(BLE_CONNECTION_OBJECT conId)
{
    TEMPORARY_RETURN_IGNORED CloseConnection(conId);
}

ssize_t BLEManagerImpl::HandleRXWrite(struct bt_conn * conId, const struct bt_gatt_attr * attr, const void * buf, uint16_t len,
                                      uint16_t offset, uint8_t flags)
{
    PacketBufferHandle packetBuf = PacketBufferHandle::NewWithData(buf, len);

    if (packetBuf.IsNull())
    {
        QueueHostEvent(DeviceEventType::kPlatformNuttxBleOutOfBuffersEvent, bt_conn_ref(conId), 0, nullptr);
        return len;
    }

    struct bt_conn * conn          = bt_conn_ref(conId);
    chip::System::PacketBuffer * data = std::move(packetBuf).UnsafeRelease();

    if (!QueueHostEvent(DeviceEventType::kPlatformNuttxBleC1WriteEvent, conn, 0, data))
    {
        // Queue full: drop the write rather than leak the reference and buffer.
        bt_conn_unref(conn);
        PacketBufferHandle::Adopt(data);
    }

    return len;
}

ssize_t BLEManagerImpl::HandleTXCCCWrite(struct bt_conn * conId, const struct bt_gatt_attr * attr, uint16_t value)
{
    if (value != BT_GATT_CCC_INDICATE && value != 0)
    {
        return BT_GATT_ERR(BT_ATT_ERR_VALUE_NOT_ALLOWED);
    }

    struct bt_conn * conn = bt_conn_ref(conId);

    if (!QueueHostEvent(DeviceEventType::kPlatformNuttxBleCCCWrite, conn, value, nullptr))
    {
        bt_conn_unref(conn);
    }

    return sizeof(value);
}

void BLEManagerImpl::HandleTXIndicated(struct bt_conn * conId, bt_gatt_indicate_params * params, uint8_t err)
{
    struct bt_conn * conn = bt_conn_ref(conId);

    if (!QueueHostEvent(DeviceEventType::kPlatformNuttxBleC2IndDoneEvent, conn, err, nullptr))
    {
        bt_conn_unref(conn);
    }
}

void BLEManagerImpl::HandleConnect(struct bt_conn * conId, uint8_t err)
{
    bt_conn_info btInfo;

    ChipLogProgress(DeviceLayer, "CHIPoBLE: GAP connected callback (err=0x%02x)", err);

    // Runs on a zblue host thread: it must not touch CHIP state, and in
    // particular must not take the CHIP stack lock -- that is a second thread
    // contending for the stack mutex, which is what the queue below exists to
    // avoid (see the comment on QueueHostEvent).
    VerifyOrExit(bt_conn_get_info(conId, &btInfo) == 0, );
    VerifyOrExit(btInfo.role == BT_CONN_ROLE_PERIPHERAL, );

    // Don't handle BLE connecting events when it is not related to CHIPoBLE.
    VerifyOrExit(sInstance.mFlags.Has(Flags::kChipoBleGattServiceRegister), );

    {
        struct bt_conn * conn = bt_conn_ref(conId);

        if (!QueueHostEvent(DeviceEventType::kPlatformNuttxBleConnected, conn, err, nullptr))
        {
            bt_conn_unref(conn);
        }
    }

exit:
    return;
}

void BLEManagerImpl::HandleDisconnect(struct bt_conn * conId, uint8_t reason)
{
    bt_conn_info btInfo;

    ChipLogProgress(DeviceLayer, "CHIPoBLE: GAP disconnected callback (reason=0x%02x)", reason);

    VerifyOrExit(bt_conn_get_info(conId, &btInfo) == 0, );
    VerifyOrExit(btInfo.role == BT_CONN_ROLE_PERIPHERAL, );
    VerifyOrExit(sInstance.mFlags.Has(Flags::kChipoBleGattServiceRegister), );

    {
        struct bt_conn * conn = bt_conn_ref(conId);

        if (!QueueHostEvent(DeviceEventType::kPlatformNuttxBleDisconnected, conn, reason, nullptr))
        {
            bt_conn_unref(conn);
        }
    }

exit:
    return;
}

} // namespace Internal
} // namespace DeviceLayer
} // namespace chip

#endif // CHIP_DEVICE_CONFIG_ENABLE_CHIPOBLE
