#include "webgpu_context.hpp"
#include <cstdint>
#include <cstdio>
#include <cstring>
#ifndef __EMSCRIPTEN__
#include <webgpu/wgpu.h>
#endif

namespace
{
std::string text(WGPUStringView v)
{
    if (!v.data)
        return "";
    return std::string(v.data, v.length == WGPU_STRLEN ? std::strlen(v.data) : v.length);
}

// A future waited for (on the desktop: the instance's events processed
// until done says so).
void waitFor(WGPUInstance instance, WGPUFuture future, const bool &done)
{
#ifdef __EMSCRIPTEN__
    (void)done;
    WGPUFutureWaitInfo info{future, false};
    wgpuInstanceWaitAny(instance, 1, &info, UINT64_MAX);
#else
    (void)future;
    for (int tries = 0; !done && tries < 100000; tries++)
        wgpuInstanceProcessEvents(instance);
#endif
}

struct Answer
{
    bool done = false;
    void *got = nullptr;
    std::string message;
};
} // namespace

// ---------------------------------------------------------------------------
// open — see the header.
// ---------------------------------------------------------------------------
bool WebGpuContext::open()
{
    WGPUInstanceDescriptor instanceInfo = WGPU_INSTANCE_DESCRIPTOR_INIT;
#ifdef __EMSCRIPTEN__
    const WGPUInstanceFeatureName timed = WGPUInstanceFeatureName_TimedWaitAny;
    instanceInfo.requiredFeatureCount = 1;
    instanceInfo.requiredFeatures = &timed;
#endif
    instance = wgpuCreateInstance(&instanceInfo);
    if (!instance)
    {
        fprintf(stderr, "WebGPU: no instance\n");
        return false;
    }
    Answer adapterAnswer;
    WGPURequestAdapterOptions options = WGPU_REQUEST_ADAPTER_OPTIONS_INIT;
    options.powerPreference = WGPUPowerPreference_HighPerformance;
    WGPURequestAdapterCallbackInfo adapterCallback = WGPU_REQUEST_ADAPTER_CALLBACK_INFO_INIT;
    adapterCallback.mode = WGPUCallbackMode_AllowProcessEvents;
    adapterCallback.callback = [](WGPURequestAdapterStatus status, WGPUAdapter got, WGPUStringView message,
                                  void *userdata1, void *) {
        Answer &a = *static_cast<Answer *>(userdata1);
        a.done = true;
        a.got = status == WGPURequestAdapterStatus_Success ? got : nullptr;
        a.message = text(message);
    };
    adapterCallback.userdata1 = &adapterAnswer;
    waitFor(instance, wgpuInstanceRequestAdapter(instance, &options, adapterCallback), adapterAnswer.done);
    adapter = static_cast<WGPUAdapter>(adapterAnswer.got);
    if (!adapter)
    {
        fprintf(stderr, "WebGPU: no adapter (%s)\n", adapterAnswer.message.c_str());
        return false;
    }
    WGPUAdapterInfo info = WGPU_ADAPTER_INFO_INIT;
    wgpuAdapterGetInfo(adapter, &info);
    // (Browsers may leave the device's name out: then whatever they say.)
    std::string said;
    for (const std::string &part : {text(info.device), text(info.description), text(info.vendor), text(info.architecture)})
        if (!part.empty() && said.find(part) == std::string::npos)
            said += (said.empty() ? "" : ", ") + part;
    described = "WebGPU on " + (said.empty() ? std::string("an adapter that does not say") : said);
    wgpuAdapterInfoFreeMembers(info);

    WGPULimits limits = WGPU_LIMITS_INIT;
    wgpuAdapterGetLimits(adapter, &limits);
    WGPUDeviceDescriptor deviceInfo = WGPU_DEVICE_DESCRIPTOR_INIT;
    deviceInfo.requiredLimits = &limits;
    // The GPU's time measured where it can be (the check prints it).
    const WGPUFeatureName timestamps = WGPUFeatureName_TimestampQuery;
    if (wgpuAdapterHasFeature(adapter, timestamps))
    {
        deviceInfo.requiredFeatureCount = 1;
        deviceInfo.requiredFeatures = &timestamps;
    }
    deviceInfo.uncapturedErrorCallbackInfo.callback = [](WGPUDevice const *, WGPUErrorType type, WGPUStringView message,
                                                         void *, void *) {
        fprintf(stderr, "WebGPU error %d: %s\n", static_cast<int>(type), text(message).c_str());
    };
    Answer deviceAnswer;
    WGPURequestDeviceCallbackInfo deviceCallback = WGPU_REQUEST_DEVICE_CALLBACK_INFO_INIT;
    deviceCallback.mode = WGPUCallbackMode_AllowProcessEvents;
    deviceCallback.callback = [](WGPURequestDeviceStatus status, WGPUDevice got, WGPUStringView message,
                                 void *userdata1, void *) {
        Answer &a = *static_cast<Answer *>(userdata1);
        a.done = true;
        a.got = status == WGPURequestDeviceStatus_Success ? got : nullptr;
        a.message = text(message);
    };
    deviceCallback.userdata1 = &deviceAnswer;
    waitFor(instance, wgpuAdapterRequestDevice(adapter, &deviceInfo, deviceCallback), deviceAnswer.done);
    device = static_cast<WGPUDevice>(deviceAnswer.got);
    if (!device)
    {
        fprintf(stderr, "WebGPU: no device (%s)\n", deviceAnswer.message.c_str());
        return false;
    }
    return true;
}

WebGpuContext::~WebGpuContext()
{
    if (device)
        wgpuDeviceRelease(device);
    if (adapter)
        wgpuAdapterRelease(adapter);
    if (instance)
        wgpuInstanceRelease(instance);
}
