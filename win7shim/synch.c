/* Эмуляция WaitOnAddress/WakeByAddress* (Windows 8.1) для Windows 7.
 * Лок-таблица из 64 корзин: ConditionVariable (есть с Vista) + хэш адреса.
 * Спurious wakeups контрактом разрешены. На Win8.1+ загрузчик использует
 * настоящий api-set, этот файл применяется только там, где его нет. */
#include <windows.h>
#include <stdint.h>
#define NBUCKETS 64
static CRITICAL_SECTION lk[NBUCKETS];
static CONDITION_VARIABLE cv[NBUCKETS];
static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
static BOOL CALLBACK init(PINIT_ONCE c, PVOID p, PVOID *o){
    for(int i=0;i<NBUCKETS;i++){InitializeCriticalSection(&lk[i]);InitializeConditionVariable(&cv[i]);}
    return TRUE;}
static int bucket(const void*a){uintptr_t u=(uintptr_t)a>>6; u^=u>>13; return (int)(u&(NBUCKETS-1));}
static int same_as(const volatile void*addr,const void*cmp,SIZE_T sz){
    switch(sz){case 1:return *(const volatile uint8_t*)addr==*(const uint8_t*)cmp;
               case 2:return *(const volatile uint16_t*)addr==*(const uint16_t*)cmp;
               case 4:return *(const volatile uint32_t*)addr==*(const uint32_t*)cmp;
               default:{uint64_t a=0,b=0;memcpy(&a,(const void*)addr,sz>8?8:sz);memcpy(&b,cmp,sz>8?8:sz);return a==b;}}}
__attribute__((stdcall))
WINBOOL WaitOnAddress(volatile VOID *Address, PVOID CompareAddress, SIZE_T AddressSize, DWORD ms)
{
    InitOnceExecuteOnce(&once, init, 0, 0);
    int b=bucket((const void*)Address);
    EnterCriticalSection(&lk[b]);
    BOOL ok=TRUE;
    if(!CompareAddress || same_as(Address,CompareAddress,AddressSize))
        ok=SleepConditionVariableCS(&cv[b],&lk[b],ms);
    LeaveCriticalSection(&lk[b]);
    return ok;
}
__attribute__((stdcall)) void WakeByAddressSingle(void *a){
    InitOnceExecuteOnce(&once, init, 0, 0);
    WakeConditionVariable(&cv[bucket(a)]);}
__attribute__((stdcall)) void WakeByAddressAll(void *a){
    InitOnceExecuteOnce(&once, init, 0, 0);
    WakeAllConditionVariable(&cv[bucket(a)]);}
