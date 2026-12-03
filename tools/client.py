"""Attach the local mod host or send it a command. Requires 64-bit Windows Python."""
import argparse
import ctypes as c
from ctypes import wintypes as w
from pathlib import Path
import sys
import time

kernel = c.WinDLL("kernel32", use_last_error=True)


def api(name, args, result):
    fn = getattr(kernel, name)
    fn.argtypes, fn.restype = args, result
    return fn


open_process = api("OpenProcess", [w.DWORD, w.BOOL, w.DWORD], w.HANDLE)
close = api("CloseHandle", [w.HANDLE], w.BOOL)


def checked(result):
    if not result:
        raise c.WinError(c.get_last_error())
    return result


def modules(handle):
    items = (c.c_void_p * 2048)()
    needed = w.DWORD()
    checked(api("K32EnumProcessModules", [w.HANDLE, c.POINTER(c.c_void_p), w.DWORD,
                                        c.POINTER(w.DWORD)], w.BOOL)(
        handle, items, c.sizeof(items), c.byref(needed)))
    if needed.value > c.sizeof(items):
        raise RuntimeError("Target module list exceeded capacity")
    for address in items[:needed.value // c.sizeof(c.c_void_p)]:
        path = c.create_unicode_buffer(32768)
        checked(api("K32GetModuleFileNameExW", [w.HANDLE, c.c_void_p, w.LPWSTR,
                                              w.DWORD], w.DWORD)(handle, address, path, len(path)))
        yield address, Path(path.value)


def preflight(pid):
    """Reject the obsolete game-local proxy before installing another set of hooks."""
    handle = checked(open_process(0x410, False, pid))
    try:
        loaded = list(modules(handle))
        game = next((path for _, path in loaded if path.name.lower() == "ds.exe"), None)
        if game is None:
            raise ValueError("Target must be ds.exe")
        if any(path.name.lower() == "avrt.dll" and path.parent == game.parent
               for _, path in loaded):
            raise RuntimeError(
                "The old game-local AVRT.dll mod is already loaded. Disable that proxy "
                "and restart the game before starting this mod; its hooks cannot be safely replaced live.")
    finally:
        close(handle)


def attach(pid, dll):
    if c.sizeof(c.c_void_p) != 8:
        raise RuntimeError("Use 64-bit Python")
    dll = Path(dll).resolve(strict=True)
    if not dll.is_file() or dll.suffix.lower() != ".dll":
        raise ValueError("Expected a DLL file")
    handle = checked(open_process(0x43A, False, pid))
    remote = thread = None
    finished = False
    try:
        path = c.create_unicode_buffer(32768)
        size = w.DWORD(len(path))
        checked(api("QueryFullProcessImageNameW", [w.HANDLE, w.DWORD, w.LPWSTR,
                                                 c.POINTER(w.DWORD)], w.BOOL)(
            handle, 0, path, c.byref(size)))
        if Path(path.value).name.lower() != "ds.exe":
            raise ValueError("Target must be ds.exe")
        get_module = api("GetModuleHandleW", [w.LPCWSTR], w.HMODULE)
        get_address = api("GetProcAddress", [w.HMODULE, c.c_char_p], c.c_void_p)
        address = checked(get_address(get_module("kernel32.dll"), b"LoadLibraryW"))
        owner = w.HMODULE()
        checked(api("GetModuleHandleExW", [w.DWORD, c.c_void_p, c.POINTER(w.HMODULE)],
                    w.BOOL)(6, address, c.byref(owner)))
        local_path = c.create_unicode_buffer(32768)
        checked(api("GetModuleFileNameW", [w.HMODULE, w.LPWSTR, w.DWORD], w.DWORD)(
            owner, local_path, len(local_path)))
        owner_name = Path(local_path.value).name.lower()
        target = next((base + address - owner.value for base, name in modules(handle)
                       if name.name.lower() == owner_name), None)
        if target is None:
            raise RuntimeError("Loader module not found in target")
        argument = (str(dll) + "\0").encode("utf-16le")
        remote = checked(api("VirtualAllocEx", [w.HANDLE, c.c_void_p, c.c_size_t,
                                               w.DWORD, w.DWORD], c.c_void_p)(
            handle, None, len(argument), 0x3000, 4))
        written = c.c_size_t()
        checked(api("WriteProcessMemory", [w.HANDLE, c.c_void_p, c.c_void_p, c.c_size_t,
                                          c.POINTER(c.c_size_t)], w.BOOL)(
            handle, remote, argument, len(argument), c.byref(written)))
        if written.value != len(argument):
            raise RuntimeError("Incomplete loader argument write")
        thread = checked(api("CreateRemoteThread", [w.HANDLE, c.c_void_p, c.c_size_t,
                                                    c.c_void_p, c.c_void_p, w.DWORD,
                                                    c.c_void_p], w.HANDLE)(
            handle, None, 0, target, remote, 0, None))
        if api("WaitForSingleObject", [w.HANDLE, w.DWORD], w.DWORD)(thread, 15000) != 0:
            raise RuntimeError("Loader still running; its argument is retained until process exit")
        finished = True
        if not any(str(name).casefold() == str(dll).casefold() for _, name in modules(handle)):
            raise RuntimeError("LoadLibrary did not load the requested DLL")
        print("Host DLL loaded")
    finally:
        if thread:
            close(thread)
        if remote and (finished or not thread):
            api("VirtualFreeEx", [w.HANDLE, c.c_void_p, c.c_size_t, w.DWORD], w.BOOL)(
                handle, remote, 0, 0x8000)
        close(handle)


def command(pid, arguments):
    if any(any(ch in part for ch in "\t\r\n") for part in arguments):
        raise ValueError("Command arguments cannot contain tabs or newlines")
    create = api("CreateFileW", [w.LPCWSTR, w.DWORD, w.DWORD, c.c_void_p, w.DWORD,
                                w.DWORD, w.HANDLE], w.HANDLE)
    name = rf"\\.\pipe\DSDevHost-{pid}"
    invalid = w.HANDLE(-1).value
    for attempt in range(31):
        handle = create(name, 0xC0000000, 0, None, 3, 0, None)
        if handle != invalid:
            break
        error = c.get_last_error()
        if error not in (2, 231) or attempt == 30:
            raise c.WinError(error)
        time.sleep(0.01)
    try:
        data = "\t".join(arguments).encode()
        if len(data) >= 65536:
            raise ValueError("Command exceeds host buffer")
        size = w.DWORD()
        checked(api("WriteFile", [w.HANDLE, c.c_void_p, w.DWORD, c.POINTER(w.DWORD),
                                  c.c_void_p], w.BOOL)(handle, data, len(data), c.byref(size), None))
        if size.value != len(data):
            raise RuntimeError("Incomplete command write")
        buffer = c.create_string_buffer(65536)
        checked(api("ReadFile", [w.HANDLE, c.c_void_p, w.DWORD, c.POINTER(w.DWORD),
                                 c.c_void_p], w.BOOL)(
            handle, buffer, len(buffer), c.byref(size), None))
        reply = buffer.raw[:size.value].decode()
        print(reply)
        if reply.startswith("ERR"):
            raise RuntimeError(reply)
        return reply
    finally:
        close(handle)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int, help="running ds.exe process ID")
    parser.add_argument("command", help="preflight, check, attach, status, load, reload, unload, call or run")
    parser.add_argument("arguments", nargs="*")
    args = parser.parse_args()
    if args.pid <= 0:
        parser.error("PID must be positive")
    try:
        if args.command == "preflight":
            preflight(args.pid)
        elif args.command == "attach":
            if len(args.arguments) != 1:
                parser.error("attach requires an absolute host DLL path")
            attach(args.pid, args.arguments[0])
        else:
            command(args.pid, ["ping"] if args.command == "check" else [args.command, *args.arguments])
    except (OSError, RuntimeError, ValueError) as error:
        if args.command != "check":
            print(f"Error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
