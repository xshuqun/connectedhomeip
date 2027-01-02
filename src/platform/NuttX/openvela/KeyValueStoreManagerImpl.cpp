/*
 *
 *    Copyright (c) 2021 Project CHIP Authors
 *    All rights reserved.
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
 *          KeyValueStoreManagerImpl for the openvela NuttX overlay. The
 *          persistent store is implemented by the SDK matter_kvs_* API.
 */

/* KeyValueStoreManager.h must come first so it can pull in this file's
 * header through KEYVALUESTOREMANAGERIMPL_HEADER before defining the inline
 * forwarding methods.
 */
#include <platform/KeyValueStoreManager.h>

#include <platform/NuttX/openvela/KeyValueStoreManagerImpl.h>

#include <errno.h>
#include <stdint.h>

#include <lib/support/CodeUtils.h>

#include <matter_kvs.h>

namespace chip {
namespace DeviceLayer {
namespace PersistedStorage {

namespace {

CHIP_ERROR MapKvError(int rc)
{
    switch (rc)
    {
    case 0:
        return CHIP_NO_ERROR;
    case -ENOENT:
        return CHIP_ERROR_PERSISTED_STORAGE_VALUE_NOT_FOUND;
    case -EINVAL:
        return CHIP_ERROR_INVALID_ARGUMENT;
    default:
        return CHIP_ERROR_PERSISTED_STORAGE_FAILED;
    }
}

} // namespace

KeyValueStoreManagerImpl KeyValueStoreManagerImpl::sInstance;

CHIP_ERROR KeyValueStoreManagerImpl::_Get(const char * key, void * value, size_t value_size, size_t * read_bytes_size,
                                          size_t offset_bytes)
{
    int32_t stored = 0;

    ReturnErrorOnFailure(MapKvError(matter_kvs_size(key, &stored)));

    const size_t total = static_cast<size_t>(stored);
    VerifyOrReturnError(offset_bytes <= total, CHIP_ERROR_INVALID_ARGUMENT);

    const size_t remaining = total - offset_bytes;

    if (read_bytes_size != nullptr)
    {
        *read_bytes_size = 0;
    }

    // Zero-length probe: succeed only when no bytes remain.
    if (value == nullptr || value_size == 0)
    {
        return (remaining == 0) ? CHIP_NO_ERROR : CHIP_ERROR_BUFFER_TOO_SMALL;
    }

    VerifyOrReturnError(offset_bytes <= static_cast<size_t>(INT32_MAX) && remaining <= static_cast<size_t>(INT32_MAX),
                        CHIP_ERROR_INVALID_ARGUMENT);

    const size_t copy_size = (value_size < remaining) ? value_size : remaining;

    if (copy_size > 0)
    {
        VerifyOrReturnError(copy_size <= static_cast<size_t>(INT32_MAX), CHIP_ERROR_INVALID_ARGUMENT);

        int32_t read = 0;
        ReturnErrorOnFailure(MapKvError(matter_kvs_get(key, value, static_cast<int32_t>(copy_size),
                                                       static_cast<int32_t>(offset_bytes), &read)));
        VerifyOrReturnError(read == static_cast<int32_t>(copy_size), CHIP_ERROR_PERSISTED_STORAGE_FAILED);
    }

    if (read_bytes_size != nullptr)
    {
        *read_bytes_size = copy_size;
    }

    return (copy_size < remaining) ? CHIP_ERROR_BUFFER_TOO_SMALL : CHIP_NO_ERROR;
}

CHIP_ERROR KeyValueStoreManagerImpl::_Put(const char * key, const void * value, size_t value_size)
{
    VerifyOrReturnError((value != nullptr) || (value_size == 0), CHIP_ERROR_INVALID_ARGUMENT);
    VerifyOrReturnError(value_size <= static_cast<size_t>(INT32_MAX), CHIP_ERROR_INVALID_ARGUMENT);

    return MapKvError(matter_kvs_set(key, value, static_cast<int32_t>(value_size)));
}

CHIP_ERROR KeyValueStoreManagerImpl::_Delete(const char * key)
{
    return MapKvError(matter_kvs_delete(key));
}

} // namespace PersistedStorage
} // namespace DeviceLayer
} // namespace chip
