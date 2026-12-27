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
 *          Network commissioning WiFi driver for NuttX boards.
 *
 *          The Linux flavour of this driver talks to wpa_supplicant over
 *          D-Bus.  NuttX has neither D-Bus nor glib, so this implementation
 *          drives the WLAN netdev directly with the standard wireless
 *          extensions ioctls -- the same interface the board's `wapi` tool
 *          uses, and the one the RTL8710F netdev implements
 *          (vendor/realtek/chips/rtl8710f/ameba_wlan.c):
 *
 *            SIOCSIWAUTH       WPA2 / CCMP (only when there is a passphrase)
 *            SIOCSIWENCODEEXT  the PSK passphrase, stored by the driver
 *            SIOCSIWESSID      the SSID; flags != 0 starts the association
 *            SIOCGIWAP         peer BSSID, non-zero once associated
 *
 *          Association takes seconds, so ConnectNetwork() returns
 *          immediately and a CHIP timer polls the link state -- blocking the
 *          CHIP task here would stall PASE and the BLE bridge.
 */

#include <credentials/CHIPCert.h>
#include <lib/support/CHIPMemString.h>
#include <lib/support/CodeUtils.h>
#include <lib/support/SafeInt.h>
#include <platform/CHIPDeviceLayer.h>
#include <platform/NuttX/ConnectivityUtils.h>
#include <platform/NuttX/openvela/NetworkCommissioningDriver.h>

#include <arpa/inet.h>
#include <errno.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <nuttx/config.h>
#include <nuttx/wireless/wireless.h>

#include <netutils/netlib.h>

using namespace chip;
using namespace chip::Crypto;
using namespace chip::Credentials;

namespace chip {
namespace DeviceLayer {
namespace NetworkCommissioning {

#if CHIP_DEVICE_CONFIG_ENABLE_WIFI

namespace {

constexpr char kWiFiSSIDKeyName[]        = "wifi-ssid";
constexpr char kWiFiCredentialsKeyName[] = "wifi-pass";

/* Poll interval and the association timeout (ConnectMaxTimeSeconds below). */
constexpr System::Clock::Milliseconds32 kConnectPollInterval(250);
constexpr uint8_t kConnectNetworkTimeoutSeconds = 20;

/* How long to keep polling for an address once the link is associated: DHCP
 * completes a little after the association, and mDNS cannot join the multicast
 * groups before the interface has an address.
 */
constexpr uint16_t kAddressWaitPolls = (10 * 1000) / 250;

/* Any netdev port that reports this name is a station interface. */
constexpr char kFallbackIfName[] = "wlan0";

inline CHIP_ERROR IgnoreNotFound(CHIP_ERROR err)
{
    return (err == CHIP_ERROR_PERSISTED_STORAGE_VALUE_NOT_FOUND) ? CHIP_NO_ERROR : err;
}

inline CHIP_ERROR MapIoctlError(int err)
{
    return err == 0 ? CHIP_NO_ERROR : CHIP_ERROR_POSIX(errno);
}

CHIP_ERROR SetInterfaceUp(int sock, const char * ifName)
{
    struct ifreq ifr = {};

    Platform::CopyString(ifr.ifr_name, ifName);

    ReturnErrorOnFailure(MapIoctlError(ioctl(sock, SIOCGIFFLAGS, &ifr)));

    if ((ifr.ifr_flags & IFF_UP) == 0)
    {
        ifr.ifr_flags = static_cast<short>(ifr.ifr_flags | IFF_UP);
        ReturnErrorOnFailure(MapIoctlError(ioctl(sock, SIOCSIFFLAGS, &ifr)));
    }

    return CHIP_NO_ERROR;
}

/* Hands the passphrase to the driver, which runs the 4-way handshake itself
 * (the RTL8710F glue stores it in priv->psk on SIOCSIWENCODEEXT).
 */
CHIP_ERROR SetPassphrase(int sock, const char * ifName, const uint8_t * passphrase, uint8_t passphraseLen)
{
    struct iwreq wrq = {};

    if (passphraseLen == 0)
    {
        /* Open network: make sure no stale key from a previous join is used. */
        Platform::CopyString(wrq.ifr_name, ifName);
        wrq.u.encoding.pointer = nullptr;
        wrq.u.encoding.length  = 0;
        wrq.u.encoding.flags   = IW_ENCODE_ALG_NONE;
        return MapIoctlError(ioctl(sock, SIOCSIWENCODEEXT, &wrq));
    }

    uint8_t buffer[sizeof(struct iw_encode_ext) + DeviceLayer::Internal::kMaxWiFiKeyLength] = {};

    auto * ext     = reinterpret_cast<struct iw_encode_ext *>(buffer);
    ext->alg       = IW_ENCODE_ALG_CCMP;
    ext->key_len   = passphraseLen;
    memcpy(ext->key, passphrase, passphraseLen);
    memset(&ext->addr, 0xFF, sizeof(ext->addr)); /* group (broadcast) key */

    Platform::CopyString(wrq.ifr_name, ifName);
    wrq.u.encoding.pointer = ext;
    wrq.u.encoding.length  = static_cast<uint16_t>(sizeof(struct iw_encode_ext) + passphraseLen);

    return MapIoctlError(ioctl(sock, SIOCSIWENCODEEXT, &wrq));
}

/* WPA2-PSK / CCMP.  The netdev keeps these and uses them for the next join. */
CHIP_ERROR SetSecurity(int sock, const char * ifName)
{
    struct iwreq wrq = {};

    Platform::CopyString(wrq.ifr_name, ifName);
    wrq.u.param.flags = IW_AUTH_WPA_VERSION;
    wrq.u.param.value = IW_AUTH_WPA_VERSION_WPA2;
    ReturnErrorOnFailure(MapIoctlError(ioctl(sock, SIOCSIWAUTH, &wrq)));

    Platform::CopyString(wrq.ifr_name, ifName);
    wrq.u.param.flags = IW_AUTH_CIPHER_PAIRWISE;
    wrq.u.param.value = IW_AUTH_CIPHER_CCMP;
    return MapIoctlError(ioctl(sock, SIOCSIWAUTH, &wrq));
}

/* True once the interface has a usable IPv4 address.  mDNS joins the IPv4
 * multicast group by interface address, and the NuttX stack answers -ENODEV
 * ("could not find device") when that address does not exist yet.
 */
bool HasInterfaceAddress(int sock, const char * ifName)
{
    struct ifreq ifr = {};

    Platform::CopyString(ifr.ifr_name, ifName);

    if (ioctl(sock, SIOCGIFADDR, &ifr) < 0)
    {
        return false;
    }

    const auto * addr = reinterpret_cast<const struct sockaddr_in *>(&ifr.ifr_addr);
    return addr->sin_addr.s_addr != htonl(INADDR_ANY) && addr->sin_addr.s_addr != 0;
}

bool HasIPv6LinkLocalAddress(const char * ifName)
{
    struct ifaddrs * ifaddr = nullptr;
    bool found              = false;

    if (getifaddrs(&ifaddr) != 0)
    {
        return false;
    }

    for (struct ifaddrs * ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next)
    {
        if (ifa->ifa_name == nullptr || ifa->ifa_addr == nullptr || strcmp(ifa->ifa_name, ifName) != 0 ||
            ifa->ifa_addr->sa_family != AF_INET6)
        {
            continue;
        }

        const auto * sin6 = reinterpret_cast<const struct sockaddr_in6 *>(ifa->ifa_addr);
        if (IN6_IS_ADDR_LINKLOCAL(&sin6->sin6_addr))
        {
            found = true;
            break;
        }
    }

    freeifaddrs(ifaddr);
    return found;
}

/* Runs on its own thread once the station has associated: the NuttX stack does
 * not start DHCP by itself (netinit only does so in its boot-time
 * netinit_net_bringup(), which bails out here because the SSID is provisioned
 * by Matter at runtime, not baked into the defconfig), and the IPv6
 * autoconfiguration ApplicationInit() ran at startup happened before the
 * station was associated.  Both helpers block (DHCP waits for a lease,
 * autoconfiguration for an RA), so this must stay off the CHIP task.
 */
#if (defined(CONFIG_NET_IPv4) && defined(CONFIG_NETUTILS_DHCPC)) || defined(CONFIG_NET_ICMPv6_AUTOCONF)
constexpr uint32_t kAddressConfigStackSize = 3072;
constexpr int kAddressConfigDhcpTries      = 3;

struct AddressConfigJob
{
    char ifName[32];
};

void * AddressConfigThread(void * arg)
{
    auto * job    = static_cast<AddressConfigJob *>(arg);
    char * ifName = job->ifName;
    int sock;

    /* The carrier is raised asynchronously by the WLAN driver (LPWORK) on the
     * join event; DHCP cannot send frames before IFF_RUNNING.
     */
    for (int i = 0; i < 30; i++)
    {
        struct ifreq ifr = {};
        bool running     = false;

        sock = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock < 0)
        {
            break;
        }

        Platform::CopyString(ifr.ifr_name, ifName);
        if (ioctl(sock, SIOCGIFFLAGS, &ifr) == 0)
        {
            running = (ifr.ifr_flags & IFF_RUNNING) != 0;
        }
        close(sock);

        if (running)
        {
            break;
        }

        usleep(100 * 1000);
    }

#ifdef CONFIG_NET_ICMPv6_AUTOCONF
    /* Only run autoconfiguration when the interface has no link-local address.
     * It assigns the link-local address, but also starts another round of
     * neighbor discovery and waits for a Router Advertisement, which is
     * redundant when the address already exists (the normal case on a
     * re-association).
     */
    if (HasIPv6LinkLocalAddress(ifName))
    {
        ChipLogProgress(NetworkProvisioning, "WiFi driver: %s already has an IPv6 link-local address", ifName);
    }
    else if (netlib_icmpv6_autoconfiguration(ifName) < 0)
    {
        ChipLogError(NetworkProvisioning, "WiFi driver: IPv6 autoconfiguration on %s failed: %d", ifName, errno);
    }
#endif

#if defined(CONFIG_NET_IPv4) && defined(CONFIG_NETUTILS_DHCPC)
    for (int attempt = 1; attempt <= kAddressConfigDhcpTries; attempt++)
    {
        if (netlib_obtain_ipv4addr(ifName) >= 0)
        {
            ChipLogProgress(NetworkProvisioning, "WiFi driver: DHCP lease acquired on %s", ifName);
            break;
        }

        ChipLogError(NetworkProvisioning, "WiFi driver: DHCP attempt %d on %s failed", attempt, ifName);
        usleep(1000 * 1000);
    }
#endif

    free(job);
    return nullptr;
}

void StartAddressConfiguration(const char * ifName)
{
    auto * job = static_cast<AddressConfigJob *>(malloc(sizeof(AddressConfigJob)));

    if (job == nullptr)
    {
        ChipLogError(NetworkProvisioning, "WiFi driver: out of memory starting DHCP");
        return;
    }

    Platform::CopyString(job->ifName, ifName);

    pthread_attr_t attr;
    pthread_t tid;

    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&attr, kAddressConfigStackSize);

    int err = pthread_create(&tid, &attr, AddressConfigThread, job);
    pthread_attr_destroy(&attr);

    if (err != 0)
    {
        ChipLogError(NetworkProvisioning, "WiFi driver: could not start address configuration thread: %d", err);
        free(job);
        return;
    }

    ChipLogProgress(NetworkProvisioning, "WiFi driver: configuring addresses on %s", ifName);
}
#else
void StartAddressConfiguration(const char * ifName)
{
    (void) ifName;
}
#endif

/* Sets the SSID and, on a station interface, starts the association. */
CHIP_ERROR SetSsid(int sock, const char * ifName, const uint8_t * ssid, uint8_t ssidLen)
{
    struct iwreq wrq = {};

    Platform::CopyString(wrq.ifr_name, ifName);
    wrq.u.essid.pointer = const_cast<uint8_t *>(ssid);
    wrq.u.essid.length  = ssidLen;
    wrq.u.essid.flags   = IW_ESSID_ON;

    return MapIoctlError(ioctl(sock, SIOCSIWESSID, &wrq));
}

} // namespace

CHIP_ERROR LinuxWiFiDriver::Init(BaseDriver::NetworkStatusChangeCallback * networkStatusChangeCallback)
{
    CHIP_ERROR err;
    WiFiNetwork network;
    size_t valueLen = 0;

    /* The driver reports association state itself, so the callback the
     * framework hands us has nowhere to go.
     */
    (void) networkStatusChangeCallback;

    auto & kvs = PersistedStorage::KeyValueStoreMgr();

    SuccessOrExit(err = IgnoreNotFound(kvs.Get(kWiFiSSIDKeyName, network.ssid, sizeof(network.ssid), &valueLen)));
    if (valueLen != 0)
    {
        network.ssidLen = static_cast<uint8_t>(valueLen);

        SuccessOrExit(err = kvs.Get(kWiFiCredentialsKeyName, network.credentials, sizeof(network.credentials), &valueLen));
        network.credentialsLen = static_cast<uint8_t>(valueLen);

        mStagingNetwork = mSavedNetwork = network;
    }

    /* Find the station netdev.  GetWiFiInterfaceName() looks for the Linux
     * "wl*" naming; the RTL8710F glue registers "wlan0"/"wlan1", so fall back
     * to the station name if the search comes up empty.
     */
    if (chip::DeviceLayer::Internal::ConnectivityUtils::GetWiFiInterfaceName(mIfName, sizeof(mIfName)) != CHIP_NO_ERROR)
    {
        Platform::CopyString(mIfName, kFallbackIfName);
    }

    mSock = socket(AF_INET, SOCK_DGRAM, 0);
    VerifyOrExit(mSock >= 0, err = CHIP_ERROR_POSIX(errno));

    ChipLogProgress(NetworkProvisioning, "WiFi driver: interface %s, staging network '%s'", mIfName,
                    NullTerminated(mStagingNetwork.ssid, mStagingNetwork.ssidLen).c_str());

    err = CHIP_NO_ERROR;

    /* Re-join the persisted network.  On Linux wpa_supplicant does this from its
     * own configuration; here nothing else would ever bring the station up
     * after a reboot, so the device would come back without a network (and
     * therefore without mDNS or operational connectivity).
     */
    if (!mStagingNetwork.Empty())
    {
        ConnectNetwork(ByteSpan(mStagingNetwork.ssid, mStagingNetwork.ssidLen), nullptr /* no commissioning callback */);
    }

exit:
    if (err != CHIP_NO_ERROR)
    {
        ChipLogError(NetworkProvisioning, "WiFi driver: init failed: %" CHIP_ERROR_FORMAT, err.Format());
        if (mSock >= 0)
        {
            close(mSock);
            mSock = -1;
        }
    }

    return err;
}

void LinuxWiFiDriver::Shutdown()
{
    DeviceLayer::SystemLayer().CancelTimer(HandleConnectPoll, this);

    if (mSock >= 0)
    {
        close(mSock);
        mSock = -1;
    }

    mConnectCallback = nullptr;
}

bool LinuxWiFiDriver::IsAssociated()
{
    struct iwreq wrq = {};

    if (mSock < 0)
    {
        return false;
    }

    Platform::CopyString(wrq.ifr_name, mIfName);

    if (ioctl(mSock, SIOCGIWAP, &wrq) < 0)
    {
        return false;
    }

    /* SIOCGIWAP zeroes sa_data and fills in the BSSID once associated. */
    static const uint8_t kEmptyAddress[6] = {};
    return memcmp(wrq.u.ap_addr.sa_data, kEmptyAddress, sizeof(kEmptyAddress)) != 0;
}

CHIP_ERROR LinuxWiFiDriver::CommitConfiguration()
{
    auto & kvs = PersistedStorage::KeyValueStoreMgr();

    ReturnErrorOnFailure(kvs.Put(kWiFiSSIDKeyName, mStagingNetwork.ssid, mStagingNetwork.ssidLen));
    ReturnErrorOnFailure(kvs.Put(kWiFiCredentialsKeyName, mStagingNetwork.credentials, mStagingNetwork.credentialsLen));

    mSavedNetwork = mStagingNetwork;
    return CHIP_NO_ERROR;
}

CHIP_ERROR LinuxWiFiDriver::RevertConfiguration()
{
    mStagingNetwork = mSavedNetwork;
    return CHIP_NO_ERROR;
}

Status LinuxWiFiDriver::AddOrUpdateNetwork(ByteSpan ssid, ByteSpan credentials, MutableCharSpan & outDebugText,
                                           uint8_t & outNetworkIndex)
{
    outDebugText.reduce_size(0);
    outNetworkIndex = 0;
    VerifyOrReturnError(mStagingNetwork.Empty() || mStagingNetwork.Matches(ssid), Status::kBoundsExceeded);

    // Do the check before setting the values, so the data is not updated on error.
    VerifyOrReturnError(credentials.size() <= sizeof(mStagingNetwork.credentials), Status::kOutOfRange);
    VerifyOrReturnError(!ssid.empty() && ssid.size() <= sizeof(mStagingNetwork.ssid), Status::kOutOfRange);

    memcpy(mStagingNetwork.credentials, credentials.data(), credentials.size());
    mStagingNetwork.credentialsLen = static_cast<decltype(mStagingNetwork.credentialsLen)>(credentials.size());

    memcpy(mStagingNetwork.ssid, ssid.data(), ssid.size());
    mStagingNetwork.ssidLen = static_cast<decltype(mStagingNetwork.ssidLen)>(ssid.size());

    return Status::kSuccess;
}

Status LinuxWiFiDriver::RemoveNetwork(ByteSpan networkId, MutableCharSpan & outDebugText, uint8_t & outNetworkIndex)
{
    outDebugText.reduce_size(0);
    outNetworkIndex = 0;
    VerifyOrReturnError(mStagingNetwork.Matches(networkId), Status::kNetworkIDNotFound);

    // Use empty ssid for representing invalid network
    mStagingNetwork.ssidLen = 0;
    return Status::kSuccess;
}

Status LinuxWiFiDriver::ReorderNetwork(ByteSpan networkId, uint8_t index, MutableCharSpan & outDebugText)
{
    outDebugText.reduce_size(0);
    VerifyOrReturnError(mStagingNetwork.Matches(networkId), Status::kNetworkIDNotFound);
    VerifyOrReturnError(index == 0, Status::kOutOfRange);
    // We only support one network, so reorder is actually no-op.
    return Status::kSuccess;
}

void LinuxWiFiDriver::ConnectNetwork(ByteSpan networkId, ConnectCallback * callback)
{
    CHIP_ERROR err          = CHIP_NO_ERROR;
    Status networkingStatus = Status::kSuccess;

    VerifyOrExit(mSock >= 0, networkingStatus = Status::kUnknownError);
    VerifyOrExit(mStagingNetwork.Matches(networkId), networkingStatus = Status::kNetworkIDNotFound);

    ChipLogProgress(NetworkProvisioning, "WiFi driver: joining '%s'",
                    NullTerminated(mStagingNetwork.ssid, mStagingNetwork.ssidLen).c_str());

    SuccessOrExit(err = SetInterfaceUp(mSock, mIfName));

    /* Order matters for the RTL8710F glue: the passphrase has to be stored
     * before SIOCSIWESSID triggers the association.  For an open network the
     * stale-key clear in SetPassphrase() is best effort, so its error is not
     * fatal.
     */
    if (mStagingNetwork.credentialsLen != 0)
    {
        SuccessOrExit(err = SetSecurity(mSock, mIfName));
    }

    TEMPORARY_RETURN_IGNORED SetPassphrase(mSock, mIfName, mStagingNetwork.credentials, mStagingNetwork.credentialsLen);

    SuccessOrExit(err = SetSsid(mSock, mIfName, mStagingNetwork.ssid, mStagingNetwork.ssidLen));

    /* Done on the CHIP task: the association happens in the background. */
    mConnectCallback      = callback;
    mAwaitingAddress      = false;
    mAddressConfigStarted = false;
    mConnectPollsLeft =
        static_cast<uint16_t>((kConnectNetworkTimeoutSeconds * 1000) / kConnectPollInterval.count());
    DeviceLayer::SystemLayer().StartTimer(kConnectPollInterval, HandleConnectPoll, this);

    return;

exit:
    if (networkingStatus == Status::kSuccess)
    {
        networkingStatus = Status::kUnknownError;
    }

    ChipLogError(NetworkProvisioning, "WiFi driver: failed to start join: %" CHIP_ERROR_FORMAT, err.Format());
    if (callback != nullptr)
    {
        callback->OnResult(networkingStatus, CharSpan(), 0);
    }
}

void LinuxWiFiDriver::HandleConnectPoll(System::Layer * layer, void * arg)
{
    auto * driver = static_cast<LinuxWiFiDriver *>(arg);

    if (!driver->IsAssociated())
    {
        driver->mAwaitingAddress = false;

        if (driver->mConnectPollsLeft == 0)
        {
            ChipLogError(NetworkProvisioning, "WiFi driver: association timed out");

            auto * callback          = driver->mConnectCallback;
            driver->mConnectCallback = nullptr;
            if (callback != nullptr)
            {
                callback->OnResult(Status::kNetworkNotFound, CharSpan(), 0);
            }
            return;
        }

        driver->mConnectPollsLeft--;
        layer->StartTimer(kConnectPollInterval, HandleConnectPoll, driver);
        return;
    }

    /* Associated: start DHCP and ICMPv6 autoconfiguration on a worker thread
     * (both block), then wait for the address to appear.  Bumping the budget
     * once gives the address phase its own timeout instead of sharing the
     * association one.
     */
    if (!driver->mAwaitingAddress)
    {
        driver->mAwaitingAddress  = true;
        driver->mConnectPollsLeft = kAddressWaitPolls;
    }

    if (!driver->mAddressConfigStarted)
    {
        driver->mAddressConfigStarted = true;
        StartAddressConfiguration(driver->mIfName);
    }

    if (!HasInterfaceAddress(driver->mSock, driver->mIfName))
    {
        if (driver->mConnectPollsLeft > 0)
        {
            driver->mConnectPollsLeft--;
            layer->StartTimer(kConnectPollInterval, HandleConnectPoll, driver);
            return;
        }

        /* Report the join as successful -- the link is up -- but leave mDNS
         * alone until there is an address to bind to.
         */
        ChipLogError(NetworkProvisioning, "WiFi driver: associated with '%s' but it has no IPv4 address",
                     NullTerminated(driver->mStagingNetwork.ssid, driver->mStagingNetwork.ssidLen).c_str());
    }
    else
    {
        ChipLogProgress(NetworkProvisioning, "WiFi driver: associated with '%s'",
                        NullTerminated(driver->mStagingNetwork.ssid, driver->mStagingNetwork.ssidLen).c_str());

        /* mDNS is re-announced by the platform's interface watcher
         * (ConnectivityManagerImpl::PollWiFiLink), which sees the same
         * transition and also covers links brought up by other means.
         */
    }

    auto * callback          = driver->mConnectCallback;
    driver->mConnectCallback = nullptr;
    if (callback != nullptr)
    {
        callback->OnResult(Status::kSuccess, CharSpan(), 0);
    }
}

void LinuxWiFiDriver::ScanNetworks(ByteSpan ssid, WiFiDriver::ScanCallback * callback)
{
    /* Not implemented: the netdev serves SIOCGIWSCAN as an event stream whose
     * parsing is not worth carrying in the firmware.  Commissioning only scans
     * when the controller asks for it (chip-tool --attempt-wifi-scan); the
     * join itself does not need the result list, so report "no networks".
     */
    (void) ssid;

    ChipLogProgress(NetworkProvisioning, "WiFi driver: scan requested, reporting an empty result set");
    callback->OnFinished(Status::kSuccess, CharSpan(), nullptr);
}

size_t LinuxWiFiDriver::WiFiNetworkIterator::Count()
{
    return driver->mStagingNetwork.Empty() ? 0 : 1;
}

bool LinuxWiFiDriver::WiFiNetworkIterator::Next(Network & item)
{
    if (exhausted || driver->mStagingNetwork.Empty())
    {
        return false;
    }

    memcpy(item.networkID, driver->mStagingNetwork.ssid, driver->mStagingNetwork.ssidLen);
    item.networkIDLen = driver->mStagingNetwork.ssidLen;
    item.connected    = driver->IsAssociated();
    exhausted         = true;

    return true;
}

#endif // CHIP_DEVICE_CONFIG_ENABLE_WIFI

} // namespace NetworkCommissioning
} // namespace DeviceLayer
} // namespace chip
