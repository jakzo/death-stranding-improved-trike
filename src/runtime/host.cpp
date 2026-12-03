#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <sddl.h>
#include "MinHook.h"
#include "physics/bridge.hpp"
#include "physics/build_bindings.hpp"
#include "sdk.hpp"
#include <atomic>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
namespace fs = std::filesystem;
namespace {
HMODULE self{};
std::uintptr_t base{};
fs::path folder;
HANDLE logFile = INVALID_HANDLE_VALUE;
SRWLOCK logLock = SRWLOCK_INIT, gate = SRWLOCK_INIT;
DSControllerCallback controller{};
DSMessageCallback message{};
void *callbackUser{}, *callbackOwner{};
using CFn = void (*)(void *, float);
using MFn = void (*)(void *, void *);
CFn originalController{};
MFn originalMessage{};
bool hooksInstalled{};
std::wstring wide(const std::string &s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, w.data(), n);
    if (n)
        w.pop_back();
    return w;
}
std::string utf8(const std::wstring &w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s(n, '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    if (n)
        s.pop_back();
    return s;
}
void log(const char *text) {
    AcquireSRWLockExclusive(&logLock);
    if (logFile != INVALID_HANDLE_VALUE) {
        DWORD written;
        std::string s = std::to_string(GetTickCount64()) + " " + text + "\r\n";
        WriteFile(logFile, s.data(), DWORD(s.size()), &written, nullptr);
        FlushFileBuffers(logFile);
    }
    ReleaseSRWLockExclusive(&logLock);
}
std::uint64_t hash(const unsigned char *p, std::size_t n) {
    std::uint64_t h = 14695981039346656037ull;
    for (std::size_t i = 0; i < n; ++i)
        h = (h ^ p[i]) * 1099511628211ull;
    return h;
}
int invokeController(DSControllerCallback fn, void *u, void *c, float dt) {
    __try {
        return fn(u, c, dt);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Plugin controller exception");
        return 0;
    }
}
void invokeMessage(DSMessageCallback fn, void *u, void *e, void *m) {
    __try {
        fn(u, e, m);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        log("Plugin message exception");
    }
}
void controllerDispatch(void *c, float dt) {
    int handled = 0;
    AcquireSRWLockShared(&gate);
    if (controller)
        handled = invokeController(controller, callbackUser, c, dt);
    ReleaseSRWLockShared(&gate);
    if (!handled)
        originalController(c, dt);
}
void messageDispatch(void *e, void *m) {
    originalMessage(e, m);
    AcquireSRWLockShared(&gate);
    if (message)
        invokeMessage(message, callbackUser, e, m);
    ReleaseSRWLockShared(&gate);
}
bool installHooks() {
    if (hooksInstalled)
        return true;
    for (int i = 0; i < 2; ++i) {
        const auto &f = trike::build::functions[i];
        if (hash(reinterpret_cast<unsigned char *>(base + f.rva), 32) != f.hash) {
            log("Unsupported game code or conflicting hook at target.");
            return false;
        }
    }
    if (MH_Initialize() != MH_OK)
        return false;
    if (MH_CreateHook(reinterpret_cast<void *>(base + trike::build::functions[0].rva),
                      controllerDispatch,
                      reinterpret_cast<void **>(&originalController)) != MH_OK ||
        MH_CreateHook(reinterpret_cast<void *>(base + trike::build::functions[1].rva),
                      messageDispatch, reinterpret_cast<void **>(&originalMessage)) != MH_OK) {
        MH_Uninitialize();
        return false;
    }
    MH_QueueEnableHook(reinterpret_cast<void *>(base + trike::build::functions[0].rva));
    MH_QueueEnableHook(reinterpret_cast<void *>(base + trike::build::functions[1].rva));
    if (MH_ApplyQueued() != MH_OK) {
        MH_DisableHook(MH_ALL_HOOKS);
        MH_Uninitialize();
        return false;
    }
    hooksInstalled = true;
    log("Permanent native dispatch hooks installed");
    return true;
}
int setCallbacks(void *owner, DSControllerCallback c, DSMessageCallback m, void *u) {
    if (!installHooks())
        return 0;
    AcquireSRWLockExclusive(&gate);
    if (callbackOwner && callbackOwner != owner) {
        ReleaseSRWLockExclusive(&gate);
        return 0;
    }
    callbackOwner = owner;
    controller = c;
    message = m;
    callbackUser = u;
    ReleaseSRWLockExclusive(&gate);
    return 1;
}
void clearCallbacks(void *owner) {
    AcquireSRWLockExclusive(&gate);
    if (callbackOwner == owner) {
        controller = nullptr;
        message = nullptr;
        callbackUser = nullptr;
        callbackOwner = nullptr;
    }
    ReleaseSRWLockExclusive(&gate);
}
struct Plugin {
    std::string name;
    fs::path original, shadow;
    std::string config;
    HMODULE module{};
    DSDevStopFn stop{};
    DSDevCommandFn command{};
    DSDevHostApi api{};
};
std::map<std::string, std::unique_ptr<Plugin>> plugins;
std::uint64_t generation{};
bool validName(const std::string &name) {
    return !name.empty() && name.size() < 64 &&
           name.find_first_not_of(
               "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") ==
               std::string::npos;
}
std::string unload(const std::string &name) {
    auto it = plugins.find(name);
    if (it == plugins.end())
        return "ERR plugin not loaded";
    auto &p = *it->second;
    clearCallbacks(&p);
    if (!p.stop || !p.stop())
        return "ERR plugin refused to stop; module kept loaded";
    FreeLibrary(p.module);
    std::error_code ec;
    fs::remove(p.shadow, ec);
    plugins.erase(it);
    log(("Unloaded " + name).c_str());
    return "OK unloaded " + name;
}
std::string load(const std::string &name, const std::string &path, const std::string &config) {
    if (!validName(name))
        return "ERR invalid plugin name";
    if (plugins.count(name))
        return "ERR already loaded; use reload";
    fs::path source = wide(path);
    if (!source.is_absolute() || !fs::is_regular_file(source))
        return "ERR expected existing absolute DLL path";
    auto p = std::make_unique<Plugin>();
    p->name = name;
    p->original = source;
    p->config = config;
    fs::create_directories(folder / L"shadow");
    p->shadow = folder / L"shadow" /
                (wide(name) + L"-" + std::to_wstring(++generation) + L"-" +
                 std::to_wstring(GetTickCount64()) + L".dll");
    fs::copy_file(source, p->shadow);
    p->module = LoadLibraryExW(p->shadow.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (!p->module)
        return "ERR LoadLibrary " + std::to_string(GetLastError());
    auto start = reinterpret_cast<DSDevStartFn>(GetProcAddress(p->module, "DSDevStart"));
    p->stop = reinterpret_cast<DSDevStopFn>(GetProcAddress(p->module, "DSDevStop"));
    p->command = reinterpret_cast<DSDevCommandFn>(GetProcAddress(p->module, "DSDevCommand"));
    if (!start || !p->stop) {
        FreeLibrary(p->module);
        return "ERR missing Start/Stop ABI";
    }
    p->api = {DSDEV_ABI, sizeof(DSDevHostApi), base, p.get(), log, setCallbacks, clearCallbacks};
    if (!start(&p->api, config.c_str())) {
        clearCallbacks(p.get());
        if (p->stop())
            FreeLibrary(p->module);
        else
            plugins[name] = std::move(p);
        return "ERR plugin Start failed";
    }
    plugins[name] = std::move(p);
    log(("Loaded " + name).c_str());
    return "OK loaded " + name;
}
std::string run(const std::string &path) {
    fs::path source = wide(path);
    if (!source.is_absolute())
        return "ERR absolute path required";
    fs::create_directories(folder / L"shadow");
    auto shadow = folder / L"shadow" / (L"run-" + std::to_wstring(++generation) + L".dll");
    fs::copy_file(source, shadow);
    HMODULE mod = LoadLibraryExW(shadow.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (!mod)
        return "ERR LoadLibrary";
    auto fn = reinterpret_cast<DSDevRunFn>(GetProcAddress(mod, "DSDevRun"));
    char reply[60000]{};
    DSDevHostApi api{DSDEV_ABI, sizeof(api), base, nullptr, log, nullptr, nullptr};
    int result = fn ? fn(&api, reply, sizeof(reply)) : 0;
    FreeLibrary(mod);
    std::error_code ec;
    fs::remove(shadow, ec);
    return std::string(result ? "OK " : "ERR ") + reply;
}
std::string command(const std::string &line) {
    std::vector<std::string> a;
    std::size_t pos = 0, start = 0;
    while ((pos = line.find('\t', start)) != std::string::npos) {
        a.push_back(line.substr(start, pos - start));
        start = pos + 1;
    }
    a.push_back(line.substr(start));
    if (a[0] == "ping")
        return "OK DSDevHost ABI1 PID " + std::to_string(GetCurrentProcessId());
    if (a[0] == "status") {
        std::string s = "OK hooks=" + std::to_string(hooksInstalled);
        for (auto &[name, p] : plugins)
            s += "\n" + name + " " + utf8(p->original.wstring());
        return s;
    }
    if (a[0] == "load" && a.size() >= 3)
        return load(a[1], a[2], a.size() > 3 ? a[3] : "");
    if (a[0] == "unload" && a.size() == 2)
        return unload(a[1]);
    if (a[0] == "reload" && a.size() >= 2) {
        auto it = plugins.find(a[1]);
        if (it == plugins.end())
            return a.size() >= 3 ? load(a[1], a[2], a.size() > 3 ? a[3] : "") : "ERR not loaded";
        auto path = a.size() > 2 ? a[2] : utf8(it->second->original.wstring());
        auto cfg = a.size() > 3 ? a[3] : it->second->config;
        auto result = unload(a[1]);
        if (result.rfind("OK", 0) != 0)
            return result;
        return load(a[1], path, cfg);
    }
    if (a[0] == "call" && a.size() >= 3) {
        auto it = plugins.find(a[1]);
        if (it == plugins.end() || !it->second->command)
            return "ERR no command entry";
        char reply[60000]{};
        int ok = it->second->command(a[2].c_str(), reply, sizeof(reply));
        return std::string(ok ? "OK " : "ERR ") + reply;
    }
    if (a[0] == "run" && a.size() == 2)
        return run(a[1]);
    return "ERR unknown command";
}
DWORD WINAPI serve(void *) {
    base = reinterpret_cast<std::uintptr_t>(GetModuleHandleW(nullptr));
    auto *dos = reinterpret_cast<IMAGE_DOS_HEADER *>(base);
    auto *nt = reinterpret_cast<IMAGE_NT_HEADERS64 *>(base + dos->e_lfanew);
    if (nt->FileHeader.TimeDateStamp != trike::build::timestamp ||
        nt->OptionalHeader.SizeOfImage != trike::build::imageSize)
        return 1;
    wchar_t path[32768]{};
    GetModuleFileNameW(self, path, 32768);
    folder = fs::path(path).parent_path();
    auto logfile = folder / (L"DSDevHost-" + std::to_wstring(GetCurrentProcessId()) + L".log");
    logFile = CreateFileW(logfile.c_str(), FILE_APPEND_DATA,
                          FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                          OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    HANDLE token{};
    if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token)) {
        log("Cannot query pipe owner");
        return 2;
    }
    DWORD size = 0;
    GetTokenInformation(token, TokenUser, nullptr, 0, &size);
    if (!size) {
        CloseHandle(token);
        return 2;
    }
    std::vector<unsigned char> buf(size);
    bool haveUser = GetTokenInformation(token, TokenUser, buf.data(), size, &size) != FALSE;
    CloseHandle(token);
    LPWSTR sid{};
    if (!haveUser ||
        !ConvertSidToStringSidW(reinterpret_cast<TOKEN_USER *>(buf.data())->User.Sid, &sid)) {
        log("Cannot identify pipe owner");
        return 2;
    }
    std::wstring sddl = L"D:P(A;;GA;;;SY)(A;;GA;;;" + std::wstring(sid) + L")";
    LocalFree(sid);
    PSECURITY_DESCRIPTOR sd{};
    if (!ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl.c_str(), SDDL_REVISION_1, &sd,
                                                              nullptr)) {
        log("Cannot secure development pipe");
        return 2;
    }
    SECURITY_ATTRIBUTES sa{sizeof(sa), sd, FALSE};
    std::wstring name = L"\\\\.\\pipe\\DSDevHost-" + std::to_wstring(GetCurrentProcessId());
    log("Development host ready");
    for (;;) {
        HANDLE pipe = CreateNamedPipeW(name.c_str(), PIPE_ACCESS_DUPLEX,
                                       PIPE_TYPE_MESSAGE | PIPE_READMODE_MESSAGE | PIPE_WAIT |
                                           PIPE_REJECT_REMOTE_CLIENTS,
                                       1, 65536, 65536, 0, &sa);
        if (pipe == INVALID_HANDLE_VALUE) {
            log("Pipe create failed");
            LocalFree(sd);
            return 2;
        }
        if (ConnectNamedPipe(pipe, nullptr) || GetLastError() == ERROR_PIPE_CONNECTED) {
            char data[65536]{};
            DWORD n{};
            if (ReadFile(pipe, data, sizeof(data) - 1, &n, nullptr)) {
                std::string reply;
                try {
                    reply = command(std::string(data, n));
                } catch (const std::exception &e) {
                    reply = std::string("ERR ") + e.what();
                }
                DWORD sent;
                WriteFile(pipe, reply.data(), DWORD(reply.size()), &sent, nullptr);
                FlushFileBuffers(pipe);
            }
        }
        DisconnectNamedPipe(pipe);
        CloseHandle(pipe);
    }
}
} // namespace
BOOL WINAPI DllMain(HINSTANCE module, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) {
        self = module;
        HANDLE t = CreateThread(nullptr, 0, serve, nullptr, 0, nullptr);
        if (t)
            CloseHandle(t);
    }
    return TRUE;
}
