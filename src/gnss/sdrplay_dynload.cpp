//SDRplay's API on Windows, loaded the first time it's used (CMake adds this
//file on Windows only): the receiver builds without SDRplay's API installed,
//and runs on a computer without it, --sdrplay saying the API isn't there.
//Its DLL is looked for beside the program, then where SDRplay's installer puts
//it, then on PATH. (x64 has one calling convention, and the API's structs are
//plain C, so MinGW's code calls SDRplay's MSVC built DLL as it is.)
//On Linux the receiver links libsdrplay_api as before.

#ifdef _WIN32

#include <windows.h>

#include "sdrplay_api.h"

#include <string>

namespace {

HMODULE api=nullptr;
bool tried=false;

HMODULE load()
{
    if(tried)return api;
    tried=true;
    char exe[MAX_PATH]={0};
    std::string here;
    if(GetModuleFileNameA(nullptr,exe,MAX_PATH))
    {
        here=exe;
        const size_t s=here.find_last_of("\\/");
        here=(s==std::string::npos)?std::string():here.substr(0,s+1);
    }
    const std::string tries[]={here+"sdrplay_api.dll",
                               "C:\\Program Files\\SDRplay\\API\\x64\\sdrplay_api.dll",
                               "sdrplay_api.dll"};
    for(const std::string &p:tries)
    {
        if(p.empty())continue;
        api=LoadLibraryA(p.c_str());
        if(api)break;
    }
    return api;
}

template<class F> F fn(const char *name)
{
    HMODULE h=load();
    if(!h)return nullptr;
    return reinterpret_cast<F>(reinterpret_cast<void*>(GetProcAddress(h,name)));
}

}

sdrplay_api_ErrT sdrplay_api_Open(void)
{
    auto f=fn<sdrplay_api_ErrT(*)(void)>("sdrplay_api_Open");
    return f?f():sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_Close(void)
{
    auto f=fn<sdrplay_api_ErrT(*)(void)>("sdrplay_api_Close");
    return f?f():sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_ApiVersion(float *apiVer)
{
    auto f=fn<sdrplay_api_ErrT(*)(float*)>("sdrplay_api_ApiVersion");
    return f?f(apiVer):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_LockDeviceApi(void)
{
    auto f=fn<sdrplay_api_ErrT(*)(void)>("sdrplay_api_LockDeviceApi");
    return f?f():sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_UnlockDeviceApi(void)
{
    auto f=fn<sdrplay_api_ErrT(*)(void)>("sdrplay_api_UnlockDeviceApi");
    return f?f():sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_GetDevices(sdrplay_api_DeviceT *devices,unsigned int *numDevs,unsigned int maxDevs)
{
    auto f=fn<sdrplay_api_ErrT(*)(sdrplay_api_DeviceT*,unsigned int*,unsigned int)>("sdrplay_api_GetDevices");
    return f?f(devices,numDevs,maxDevs):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_SelectDevice(sdrplay_api_DeviceT *device)
{
    auto f=fn<sdrplay_api_ErrT(*)(sdrplay_api_DeviceT*)>("sdrplay_api_SelectDevice");
    return f?f(device):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_ReleaseDevice(sdrplay_api_DeviceT *device)
{
    auto f=fn<sdrplay_api_ErrT(*)(sdrplay_api_DeviceT*)>("sdrplay_api_ReleaseDevice");
    return f?f(device):sdrplay_api_Fail;
}

const char *sdrplay_api_GetErrorString(sdrplay_api_ErrT err)
{
    auto f=fn<const char*(*)(sdrplay_api_ErrT)>("sdrplay_api_GetErrorString");
    if(f)return f(err);
    return "SDRplay's API isn't installed (sdrplay_api.dll: install SDRplay_RSP_API-Windows-3.15 from sdrplay.com)";
}

sdrplay_api_ErrT sdrplay_api_GetDeviceParams(HANDLE dev,sdrplay_api_DeviceParamsT **deviceParams)
{
    auto f=fn<sdrplay_api_ErrT(*)(HANDLE,sdrplay_api_DeviceParamsT**)>("sdrplay_api_GetDeviceParams");
    return f?f(dev,deviceParams):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_Init(HANDLE dev,sdrplay_api_CallbackFnsT *callbackFns,void *cbContext)
{
    auto f=fn<sdrplay_api_ErrT(*)(HANDLE,sdrplay_api_CallbackFnsT*,void*)>("sdrplay_api_Init");
    return f?f(dev,callbackFns,cbContext):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_Uninit(HANDLE dev)
{
    auto f=fn<sdrplay_api_ErrT(*)(HANDLE)>("sdrplay_api_Uninit");
    return f?f(dev):sdrplay_api_Fail;
}

sdrplay_api_ErrT sdrplay_api_Update(HANDLE dev,sdrplay_api_TunerSelectT tuner,sdrplay_api_ReasonForUpdateT reasonForUpdate,sdrplay_api_ReasonForUpdateExtension1T reasonForUpdateExt1)
{
    auto f=fn<sdrplay_api_ErrT(*)(HANDLE,sdrplay_api_TunerSelectT,sdrplay_api_ReasonForUpdateT,sdrplay_api_ReasonForUpdateExtension1T)>("sdrplay_api_Update");
    return f?f(dev,tuner,reasonForUpdate,reasonForUpdateExt1):sdrplay_api_Fail;
}

#endif
