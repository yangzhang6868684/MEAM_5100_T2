"""Read the original Nikon Z 5's live-view JPEG through Windows Portable Devices."""
import time
from ctypes import (
    byref, cast, c_ulong, c_ubyte, c_void_p, c_wchar_p,
    create_unicode_buffer, string_at, windll,
)

from comtypes import COMError, GUID
from comtypes.client import CreateObject, GetModule

api = GetModule("PortableDeviceApi.dll")
types = GetModule("PortableDeviceTypes.dll")
COMMON = GUID("{F0422A9C-5DC8-4440-B5BD-5DF28835658A}")
MTP = GUID("{4D545058-1A2E-4106-A357-771E0819FC56}")
WPD = GUID("{6AC27878-A6FA-4155-BA85-F98F491D4F33}")
CLIENT = GUID("{204D9F0C-2292-4080-9F42-40664E70F859}")
NO_DATA, BEGIN_READ, READ_DATA, END_TRANSFER = 12, 13, 15, 17
START_LIVE_VIEW, END_LIVE_VIEW, GET_LIVE_VIEW_IMAGE = 0x9201, 0x9202, 0x9203


def key(pid, group=MTP):
    return api._tagpropertykey(group, pid)


def values():
    return CreateObject(types.PortableDeviceValues, interface=api.IPortableDeviceValues)


class CameraBusy(Exception):
    """The camera or its Windows driver cannot serve a command yet."""


class Nikon:
    def __init__(self):
        size = c_ulong()
        cfg = windll.cfgmgr32
        if cfg.CM_Get_Device_Interface_List_SizeW(byref(size), byref(WPD), None, 0):
            raise OSError("Windows camera enumeration failed")
        buf = create_unicode_buffer(size.value)
        if cfg.CM_Get_Device_Interface_ListW(byref(WPD), None, buf, size, 0):
            raise OSError("Windows camera list changed. Retry acquisition.")
        ids = [s for s in buf[:].split("\0") if "vid_04b0&pid_0448#" in s.lower()]
        if len(ids) != 1:
            raise RuntimeError(f"Expected one connected original Nikon Z 5, found {len(ids)}")
        self.device = CreateObject(api.PortableDeviceFTM, interface=api.IPortableDevice)
        info = values()
        info.SetStringValue(key(2, CLIENT), "Z5 local live view")
        self.device.Open(ids[0], info)

    def request(self, command, op=None, context=None, count=0):
        params = values()
        params.SetGuidValue(key(1001, COMMON), MTP)
        params.SetUnsignedIntegerValue(key(1002, COMMON), command)
        if op is not None:
            params.SetUnsignedIntegerValue(key(1001), op)
            empty = CreateObject(types.PortableDevicePropVariantCollection,
                                 interface=api.IPortableDevicePropVariantCollection)
            params.SetIPortableDevicePropVariantCollectionValue(key(1002), empty)
        if context:
            params.SetStringValue(key(1006), context)
        if count:
            params.SetUnsignedIntegerValue(key(1008), count)
            params.SetBufferValue(key(1012), (c_ubyte * count)(), count)
        result = self.device.SendCommand(0, params)
        hr = result.GetErrorValue(key(1003, COMMON))
        if hr & 0xffffffff == 0x800700aa:
            raise CameraBusy("Windows reports the Nikon device is busy")
        if hr < 0:
            raise OSError(f"WPD command {command} HRESULT {hr & 0xffffffff:#010x}")
        try:
            response = result.GetUnsignedIntegerValue(key(1003))
        except COMError:
            # Intermediate transfer replies may contain only the WPD HRESULT.
            return result
        if response == 0x2019:
            raise CameraBusy("Nikon reports DeviceBusy")
        if response != 0x2001:
            raise RuntimeError(f"Nikon response {response:#06x}")
        return result

    def jpeg(self):
        deadline = time.monotonic() + 3
        while True:
            try:
                start = self.request(BEGIN_READ, GET_LIVE_VIEW_IMAGE)
                break
            except CameraBusy:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.05)

        # The raw out parameter preserves the COM pointer so it can be freed.
        ptr = c_wchar_p()
        start._IPortableDeviceValues__com_GetStringValue(byref(key(1006)), byref(ptr))
        context = ptr.value
        windll.ole32.CoTaskMemFree(cast(ptr, c_void_p))
        try:
            total = start.GetUnsignedLargeIntegerValue(key(1007))
            if not 0 < total <= 16 * 1024 * 1024:
                raise ValueError(f"Unexpected live view payload size {total}")
            data = bytearray()
            while len(data) < total:
                chunk = self.request(READ_DATA, context=context, count=min(total-len(data), 256*1024))
                buf, size = chunk.GetBufferValue(key(1012))
                try:
                    if not size:
                        raise ValueError("Short WPD transfer")
                    data.extend(string_at(buf, size))
                finally:
                    windll.ole32.CoTaskMemFree(buf)
        finally:
            self.request(END_TRANSFER, context=context)
        begin = data.find(b"\xff\xd8\xff")
        end = data.rfind(b"\xff\xd9")
        if begin < 0 or end <= begin:
            raise ValueError("Live view payload has no complete JPEG")
        return bytes(data[begin:end+2])
