#include "runtime/input_host.cpp"
#include "support/assertions.hpp"
DWORD WINAPI absentPad(DWORD, XINPUT_STATE *) {
    return ERROR_DEVICE_NOT_CONNECTED;
}
DWORD WINAPI realPad(DWORD, XINPUT_STATE *s) {
    *s = {};
    s->Gamepad.bRightTrigger = 77;
    return ERROR_SUCCESS;
}
int main() {
    original[0] = absentPad;
    XINPUT_STATE s{};
    char reply[256];
    DSDevCommand("testpad 1 0 .5 0 0 0 1", reply, sizeof(reply));
    assert(raw(0, 0, &s) == ERROR_SUCCESS && s.Gamepad.bLeftTrigger == 255 &&
           s.Gamepad.sThumbLX > 16000);
    padUntil = GetTickCount64() - 1;
    assert(raw(0, 0, &s) == ERROR_SUCCESS && s.Gamepad.bLeftTrigger == 0 &&
           s.Gamepad.sThumbLX == 0);
    original[0] = realPad;
    assert(raw(0, 0, &s) == ERROR_SUCCESS && s.Gamepad.bRightTrigger == 77);
    original[0] = absentPad;
    padUntil = GetTickCount64() - 501;
    assert(raw(0, 0, &s) == ERROR_DEVICE_NOT_CONNECTED);
    DSDevCommand("testbuttons 1000 1", reply, sizeof(reply));
    assert(raw(0, 0, &s) == ERROR_SUCCESS && s.Gamepad.wButtons == 0x1000);
    buttonsUntil = GetTickCount64() - 1;
    assert(raw(0, 0, &s) == ERROR_SUCCESS && s.Gamepad.wButtons == 0);
    puts("PASS test controller pulses release triggers/buttons before disconnect, then restore "
         "physical/disconnected state");
}
