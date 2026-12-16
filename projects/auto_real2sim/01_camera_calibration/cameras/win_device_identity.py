"""
cameras/win_device_identity.py — Windows USB 视频设备身份与 DirectShow 后端 DevicePath 关联工具

核心保证（落实 M1.1 复审 P1-2）：
    1. 提供 `enumerate_directshow_video_devices()`：直接调用与 `cv2.CAP_DSHOW` 同源的
       DirectShow `ICreateDevEnum::CreateClassEnumerator(CLSID_VideoInputDeviceCategory)`，
       读取每个后端索引对应的真实 `FriendlyName` 与 `DevicePath`，绝不拿 SetupAPI 列表索引盲配！
    2. 再通过 `parse_device_path_metadata(device_path)` 查询注册表权威 `ContainerID` 与 `VID/PID`；
    3. 保留 `enumerate_windows_video_cameras()` 仅作为辅助诊断参考，不用于索引映射。
"""

from __future__ import annotations

import ctypes
import re
import sys
from typing import Any, Dict, List

INTERNAL_CHASSIS_CONTAINER_ID = "{00000000-0000-0000-ffff-ffffffffffff}"
KSCATEGORY_VIDEO_CAMERA_GUID = "{e5323777-f976-4f5b-9b55-b94699c46e44}"

_USB_PATH_RE = re.compile(r"^\\\\\?\\([^#]+)#([^#]+)#([^#]+)#", re.IGNORECASE)
_VID_RE = re.compile(r"vid_([0-9a-f]{4})", re.IGNORECASE)
_PID_RE = re.compile(r"pid_([0-9a-f]{4})", re.IGNORECASE)
_MI_RE = re.compile(r"mi_([0-9a-f]{2})", re.IGNORECASE)


def parse_device_path_metadata(device_path: str) -> Dict[str, Any]:
    """解析 Windows 设备接口路径，并查询注册表 ContainerID / FriendlyName。"""
    path = str(device_path or "").strip()
    meta: Dict[str, Any] = {
        "device_path": path,
        "bus": "",
        "hardware_id": "",
        "instance_suffix": "",
        "instance_id": "",
        "vid": "",
        "pid": "",
        "mi": "",
        "container_id": "",
        "is_internal_chassis_container": False,
        "friendly_name": "",
    }
    if not path:
        return meta

    m = _USB_PATH_RE.match(path)
    if m:
        bus, hwid, suffix = m.group(1).upper(), m.group(2).upper(), m.group(3).upper()
        meta["bus"] = bus
        meta["hardware_id"] = hwid
        meta["instance_suffix"] = suffix
        meta["instance_id"] = f"{bus}\\{hwid}\\{suffix}"

        vm = _VID_RE.search(hwid)
        pm = _PID_RE.search(hwid)
        mm = _MI_RE.search(hwid)
        if vm:
            meta["vid"] = vm.group(1).upper()
        if pm:
            meta["pid"] = pm.group(1).upper()
        if mm:
            meta["mi"] = mm.group(1).upper()

        if sys.platform == "win32":
            try:
                import winreg

                reg_path = f"SYSTEM\\CurrentControlSet\\Enum\\{bus}\\{hwid}\\{suffix}"
                with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, reg_path) as key:
                    try:
                        cid = str(winreg.QueryValueEx(key, "ContainerID")[0] or "").strip().lower()
                        meta["container_id"] = cid
                        meta["is_internal_chassis_container"] = cid == INTERNAL_CHASSIS_CONTAINER_ID
                    except OSError:
                        pass
                    try:
                        fn = str(winreg.QueryValueEx(key, "FriendlyName")[0] or "").strip()
                        meta["friendly_name"] = fn
                    except OSError:
                        pass
            except OSError:
                pass
    return meta


def enumerate_directshow_video_devices() -> List[Dict[str, Any]]:
    """
    通过 Windows DirectShow COM (`ICreateDevEnum`, `CLSID_VideoInputDeviceCategory`) 枚举视频输入设备，
    与 `cv2.CAP_DSHOW` 后端索引严格同源，返回含 `dshow_index / friendly_name / device_path / container_id` 的列表。
    """
    if sys.platform != "win32":
        return []

    import ctypes.wintypes as wt

    class GUID(ctypes.Structure):
        _fields_ = [
            ("Data1", wt.DWORD),
            ("Data2", wt.WORD),
            ("Data3", wt.WORD),
            ("Data4", ctypes.c_ubyte * 8),
        ]

    class VARIANT(ctypes.Structure):
        _fields_ = [
            ("vt", wt.WORD),
            ("wReserved1", wt.WORD),
            ("wReserved2", wt.WORD),
            ("wReserved3", wt.WORD),
            ("bstrVal", ctypes.c_void_p),
            ("pad", ctypes.c_void_p),
        ]

    def _make_guid(s: str) -> GUID:
        s = s.strip("{}")
        p = s.split("-")
        d4 = bytes.fromhex(p[3] + p[4])
        return GUID(int(p[0], 16), int(p[1], 16), int(p[2], 16), (ctypes.c_ubyte * 8)(*d4))

    def _vtable_fn(obj_ptr: ctypes.c_void_p, idx: int, restype: Any, *argtypes: Any) -> Any:
        vtbl = ctypes.cast(obj_ptr, ctypes.POINTER(ctypes.c_void_p))[0]
        fn_addr = ctypes.cast(vtbl, ctypes.POINTER(ctypes.c_void_p))[idx]
        return ctypes.WINFUNCTYPE(restype, ctypes.c_void_p, *argtypes)(fn_addr)

    def _release(ptr: ctypes.c_void_p) -> None:
        if ptr and ptr.value:
            try:
                _vtable_fn(ptr, 2, wt.ULONG)(ptr)
            except Exception:
                pass

    ole32 = ctypes.WinDLL("ole32")
    oleaut32 = ctypes.WinDLL("oleaut32")
    ole32.CoInitializeEx.argtypes = [ctypes.c_void_p, wt.DWORD]
    ole32.CoInitializeEx.restype = ctypes.c_long
    ole32.CoUninitialize.argtypes = []
    ole32.CoUninitialize.restype = None
    ole32.CoCreateInstance.argtypes = [
        ctypes.POINTER(GUID),
        ctypes.c_void_p,
        wt.DWORD,
        ctypes.POINTER(GUID),
        ctypes.POINTER(ctypes.c_void_p),
    ]
    ole32.CoCreateInstance.restype = ctypes.c_long
    oleaut32.VariantInit.argtypes = [ctypes.POINTER(VARIANT)]
    oleaut32.VariantClear.argtypes = [ctypes.POINTER(VARIANT)]

    CLSID_SystemDeviceEnum = _make_guid("{62BE5D10-60EB-11d0-BD3B-00A0C911CE86}")
    IID_ICreateDevEnum = _make_guid("{29840822-5B84-11D0-BD3B-00A0C911CE86}")
    CLSID_VideoInputDeviceCategory = _make_guid("{860BB310-5D01-11d0-BD3B-00A0C911CE86}")
    IID_IPropertyBag = _make_guid("{55272A00-42CB-11CE-8135-00AA004BB851}")

    COINIT_APARTMENTTHREADED = 0x2
    CLSCTX_INPROC_SERVER = 0x1
    VT_BSTR = 8

    hr_init = ole32.CoInitializeEx(None, COINIT_APARTMENTTHREADED)
    did_init = hr_init in (0, 1)  # S_OK or S_FALSE

    dev_enum = ctypes.c_void_p()
    enum_mon = ctypes.c_void_p()
    results: List[Dict[str, Any]] = []
    try:
        hr = ole32.CoCreateInstance(
            ctypes.byref(CLSID_SystemDeviceEnum),
            None,
            CLSCTX_INPROC_SERVER,
            ctypes.byref(IID_ICreateDevEnum),
            ctypes.byref(dev_enum),
        )
        if hr != 0 or not dev_enum.value:
            return []

        create_enum = _vtable_fn(
            dev_enum, 3, ctypes.c_long, ctypes.POINTER(GUID), ctypes.POINTER(ctypes.c_void_p), wt.DWORD
        )
        hr = create_enum(dev_enum, ctypes.byref(CLSID_VideoInputDeviceCategory), ctypes.byref(enum_mon), 0)
        if hr != 0 or not enum_mon.value:
            return []

        next_fn = _vtable_fn(
            enum_mon, 3, ctypes.c_long, wt.ULONG, ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(wt.ULONG)
        )
        idx = 0
        while True:
            mon = ctypes.c_void_p()
            fetched = wt.ULONG(0)
            hr_next = next_fn(enum_mon, 1, ctypes.byref(mon), ctypes.byref(fetched))
            if hr_next != 0 or fetched.value == 0 or not mon.value:
                break

            bag = ctypes.c_void_p()
            props: Dict[str, str] = {}
            try:
                bind_storage = _vtable_fn(
                    mon,
                    9,
                    ctypes.c_long,
                    ctypes.c_void_p,
                    ctypes.c_void_p,
                    ctypes.POINTER(GUID),
                    ctypes.POINTER(ctypes.c_void_p),
                )
                hr_bag = bind_storage(mon, None, None, ctypes.byref(IID_IPropertyBag), ctypes.byref(bag))
                if hr_bag == 0 and bag.value:
                    read_prop = _vtable_fn(
                        bag, 3, ctypes.c_long, wt.LPCWSTR, ctypes.POINTER(VARIANT), ctypes.c_void_p
                    )
                    for key in ("FriendlyName", "DevicePath", "Description"):
                        v = VARIANT()
                        oleaut32.VariantInit(ctypes.byref(v))
                        if read_prop(bag, key, ctypes.byref(v), None) == 0 and v.vt == VT_BSTR and v.bstrVal:
                            props[key] = ctypes.wstring_at(v.bstrVal)
                        oleaut32.VariantClear(ctypes.byref(v))
            finally:
                _release(bag)
                _release(mon)

            dpath = props.get("DevicePath", "")
            meta = parse_device_path_metadata(dpath)
            if props.get("FriendlyName"):
                meta["friendly_name"] = props["FriendlyName"]
            meta["dshow_index"] = idx
            meta["backend_name"] = "DSHOW"
            results.append(meta)
            idx += 1
    except Exception:
        return []
    finally:
        _release(enum_mon)
        _release(dev_enum)
        if did_init:
            try:
                ole32.CoUninitialize()
            except Exception:
                pass
    return results


def enumerate_windows_video_cameras() -> List[Dict[str, Any]]:
    """通过 Windows SetupAPI 枚举 KSCATEGORY_VIDEO_CAMERA（仅用于辅助诊断，不可当 OpenCV 索引映射）。"""
    if sys.platform != "win32":
        return []

    import ctypes.wintypes as wt

    class GUID(ctypes.Structure):
        _fields_ = [
            ("Data1", wt.DWORD),
            ("Data2", wt.WORD),
            ("Data3", wt.WORD),
            ("Data4", ctypes.c_ubyte * 8),
        ]

    class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
        _fields_ = [
            ("cbSize", wt.DWORD),
            ("InterfaceClassGuid", GUID),
            ("Flags", wt.DWORD),
            ("Reserved", ctypes.c_size_t),
        ]

    s = KSCATEGORY_VIDEO_CAMERA_GUID.strip("{}")
    parts = s.split("-")
    d4 = bytes.fromhex(parts[3] + parts[4])
    guid = GUID(int(parts[0], 16), int(parts[1], 16), int(parts[2], 16), (ctypes.c_ubyte * 8)(*d4))

    setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
    setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID), wt.LPCWSTR, wt.HWND, wt.DWORD]
    setupapi.SetupDiGetClassDevsW.restype = wt.HANDLE
    setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
        wt.HANDLE,
        ctypes.c_void_p,
        ctypes.POINTER(GUID),
        wt.DWORD,
        ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
    ]
    setupapi.SetupDiEnumDeviceInterfaces.restype = wt.BOOL
    setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
        wt.HANDLE,
        ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
        ctypes.c_void_p,
        wt.DWORD,
        ctypes.POINTER(wt.DWORD),
        ctypes.c_void_p,
    ]
    setupapi.SetupDiGetDeviceInterfaceDetailW.restype = wt.BOOL
    setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wt.HANDLE]
    setupapi.SetupDiDestroyDeviceInfoList.restype = wt.BOOL

    DIGCF_PRESENT = 0x00000002
    DIGCF_DEVICEINTERFACE = 0x00000010
    INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value

    h_dev_info = setupapi.SetupDiGetClassDevsW(ctypes.byref(guid), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE)
    if not h_dev_info or h_dev_info == INVALID_HANDLE_VALUE:
        return []

    results: List[Dict[str, Any]] = []
    try:
        idx = 0
        while True:
            did = SP_DEVICE_INTERFACE_DATA()
            did.cbSize = ctypes.sizeof(SP_DEVICE_INTERFACE_DATA)
            if not setupapi.SetupDiEnumDeviceInterfaces(h_dev_info, None, ctypes.byref(guid), idx, ctypes.byref(did)):
                break
            req_size = wt.DWORD(0)
            setupapi.SetupDiGetDeviceInterfaceDetailW(
                h_dev_info, ctypes.byref(did), None, 0, ctypes.byref(req_size), None
            )
            if req_size.value > 0:
                buf = ctypes.create_string_buffer(req_size.value)
                ctypes.cast(buf, ctypes.POINTER(wt.DWORD))[0] = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
                if setupapi.SetupDiGetDeviceInterfaceDetailW(
                    h_dev_info, ctypes.byref(did), buf, req_size.value, None, None
                ):
                    dpath = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                    meta = parse_device_path_metadata(dpath)
                    meta["enum_index"] = idx
                    results.append(meta)
            idx += 1
    finally:
        setupapi.SetupDiDestroyDeviceInfoList(h_dev_info)
    return results
