/* Подставка ProcessPrng (Windows 10) для Windows 7: источник случайности —
 * RtlGenRandom (advapi32 SystemFunction036), доступен с XP. Кладётся рядом с
 * pcsu.exe: загрузчик находит локальный файл раньше system32. На Win10+ тоже
 * безвредна — тот же смысл. */
#include <windows.h>
#include <winbase.h>
typedef BOOLEAN (WINAPI *RGR_t)(PVOID, ULONG);
__attribute__((stdcall))
BOOL ProcessPrng(PBYTE pbBuffer, DWORD cbBuffer)
{
    HMODULE adv = LoadLibraryA("advapi32.dll");
    if (!adv) return FALSE;
    RGR_t rgr = (RGR_t)(void *)GetProcAddress(adv, "SystemFunction036");
    if (!rgr) return FALSE;
    return rgr(pbBuffer, cbBuffer) ? TRUE : FALSE;
}
