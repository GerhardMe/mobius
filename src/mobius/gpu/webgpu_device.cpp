#include "mobius/gpu/webgpu_device.hpp"
#include "mobius/gpu/gpu_physics.hpp"
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <set>
#include <string>
#ifndef __EMSCRIPTEN__
#include <webgpu/wgpu.h> // wgpuDevicePoll (wgpu-native's way to wait)
#endif

namespace mobius
{
namespace
{
WGPUStringView view(const char *text) { return WGPUStringView{text, WGPU_STRLEN}; }
WGPUStringView view(const std::string &text) { return WGPUStringView{text.data(), text.size()}; }

// ---------------------------------------------------------------------------
// prune — a WGSL source cut down to what its entry point (`main`) reaches:
// its top-level declarations (structs, constants, variables, functions)
// read apart, each one's names followed from main, the rest dropped. So a
// program declares only the buffers it uses (WebGPU limits how many a
// shader may have, and an explicit layout counts every one declared), and
// declarations of one binding under different names (the constraints as
// structs, or as words) never meet. The bindings kept: (binding, writable)
// for group 0's storage buffers.
// ---------------------------------------------------------------------------
struct Pruned
{
    std::string source;
    std::vector<std::pair<int, bool>> bindings;
};

bool isName(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }

Pruned prune(const std::string &whole)
{
    // Comments out (WGSL has no strings for // to hide in).
    std::string text;
    for (size_t k = 0; k < whole.size(); k++)
    {
        if (whole.compare(k, 2, "//") == 0)
        {
            while (k < whole.size() && whole[k] != '\n')
                k++;
        }
        if (k < whole.size())
            text += whole[k];
    }
    struct Item
    {
        std::string text, name;
        std::set<std::string> uses;
    };
    std::vector<Item> items;
    size_t k = 0;
    while (k < text.size())
    {
        while (k < text.size() && std::isspace(static_cast<unsigned char>(text[k])))
            k++;
        if (k >= text.size())
            break;
        const size_t start = k;
        const bool block = text.compare(k, 6, "struct") == 0 || text.compare(k, 2, "fn") == 0 ||
                           text.compare(k, 8, "@compute") == 0;
        if (block)
        {
            while (k < text.size() && text[k] != '{')
                k++;
            int depth = 0;
            for (; k < text.size(); k++)
            {
                depth += text[k] == '{' ? 1 : text[k] == '}' ? -1 : 0;
                if (text[k] == '}' && depth == 0)
                    break;
            }
        }
        else
            while (k < text.size() && text[k] != ';')
                k++;
        Item item;
        item.text = text.substr(start, k + 1 - start);
        k++;
        // Its name: the word after struct, fn, const or alias, or a
        // variable's (after var and its <...>).
        const std::string &t = item.text;
        size_t at = std::string::npos;
        for (const char *word : {"struct ", "fn ", "const ", "alias ", "override "})
        {
            const size_t found = t.find(word);
            if (found != std::string::npos && (at == std::string::npos || found < at))
                at = found + std::strlen(word);
        }
        const size_t var = t.find("var");
        if (var != std::string::npos && (at == std::string::npos || var < at))
        {
            at = var + 3;
            if (at < t.size() && t[at] == '<')
                at = t.find('>', at) + 1;
        }
        while (at < t.size() && std::isspace(static_cast<unsigned char>(t[at])))
            at++;
        size_t end = at;
        while (end < t.size() && isName(t[end]))
            end++;
        item.name = t.substr(at, end - at);
        // The names it uses (not those after a dot: fields).
        for (size_t c = 0; c < t.size();)
        {
            if (!isName(t[c]) || (c > 0 && isName(t[c - 1])))
            {
                c++;
                continue;
            }
            size_t e = c;
            while (e < t.size() && isName(t[e]))
                e++;
            size_t before = c;
            while (before > 0 && std::isspace(static_cast<unsigned char>(t[before - 1])))
                before--;
            if (!(before > 0 && t[before - 1] == '.'))
                item.uses.insert(t.substr(c, e - c));
            c = e;
        }
        items.push_back(item);
    }
    std::map<std::string, size_t> byName;
    for (size_t i = 0; i < items.size(); i++)
        byName[items[i].name] = i;
    std::vector<bool> kept(items.size(), false);
    std::vector<size_t> todo;
    if (byName.count("main"))
        todo.push_back(byName["main"]);
    while (!todo.empty())
    {
        const size_t i = todo.back();
        todo.pop_back();
        if (kept[i])
            continue;
        kept[i] = true;
        for (const std::string &use : items[i].uses)
        {
            auto found = byName.find(use);
            if (found != byName.end() && !kept[found->second])
                todo.push_back(found->second);
        }
    }
    Pruned out;
    for (size_t i = 0; i < items.size(); i++)
    {
        if (!kept[i])
            continue;
        out.source += items[i].text + "\n";
        const std::string &t = items[i].text;
        const size_t group = t.find("@group(0)"), binding = t.find("@binding(");
        if (group != std::string::npos && binding != std::string::npos && t.find("var<storage") != std::string::npos)
            out.bindings.push_back({std::atoi(t.c_str() + binding + 9), t.find("read_write") != std::string::npos});
    }
    std::sort(out.bindings.begin(), out.bindings.end());
    return out;
}

// What a popped error scope said, and whether it has.
struct ScopeResult
{
    bool done = false, failed = false;
    std::string message;
};
void scopePopped(WGPUPopErrorScopeStatus status, WGPUErrorType type, WGPUStringView message, void *userdata1, void *)
{
    ScopeResult &result = *static_cast<ScopeResult *>(userdata1);
    result.done = true;
    result.failed = status != WGPUPopErrorScopeStatus_Success || type != WGPUErrorType_NoError;
    if (message.data)
        result.message.assign(message.data, message.length == WGPU_STRLEN ? std::strlen(message.data) : message.length);
}

struct MapTicket
{
    bool *mapped, *failed;
    long ticket;
    const long *current;
};
} // namespace

WebGpuDevice::WebGpuDevice(WGPUInstance instance, WGPUDevice device)
    : instance(instance), device(device), queue(wgpuDeviceGetQueue(device))
{
}

// ---------------------------------------------------------------------------
// init — see the header: the uniforms' layout and buffer (UNIFORM_SLOT
// bytes a dispatch, WebGPU's usual offset alignment), then each program
// pruned, its bindings counted against the device's limit, and built.
// ---------------------------------------------------------------------------
bool WebGpuDevice::init()
{
    WGPUBindGroupLayoutEntry entry = WGPU_BIND_GROUP_LAYOUT_ENTRY_INIT;
    entry.binding = 0;
    entry.visibility = WGPUShaderStage_Compute;
    entry.buffer.type = WGPUBufferBindingType_Uniform;
    entry.buffer.hasDynamicOffset = true;
    entry.buffer.minBindingSize = UNIFORM_SLOT;
    WGPUBindGroupLayoutDescriptor layout = WGPU_BIND_GROUP_LAYOUT_DESCRIPTOR_INIT;
    layout.label = view("uniforms");
    layout.entryCount = 1;
    layout.entries = &entry;
    uniformLayout = wgpuDeviceCreateBindGroupLayout(device, &layout);

    std::vector<Pruned> pruned(GpuPhysics::PROGRAMS);
    for (int p = 0; p < GpuPhysics::PROGRAMS; p++)
    {
        const std::string source = webGpuSource(p);
        if (source.empty())
            continue;
        pruned[p] = prune(source);
        widest = std::max(widest, static_cast<int>(pruned[p].bindings.size()));
    }
    WGPULimits limits = WGPU_LIMITS_INIT;
    wgpuDeviceGetLimits(device, &limits);
    if (static_cast<int>(limits.maxStorageBuffersPerShaderStage) < widest)
    {
        fprintf(stderr, "WebGPU: the device allows %u storage buffers a shader, the physics needs %d\n",
                limits.maxStorageBuffersPerShaderStage, widest);
        return false;
    }
    timestamps = wgpuDeviceHasFeature(device, WGPUFeatureName_TimestampQuery);
    if (timestamps)
    {
        WGPUQuerySetDescriptor queries = WGPU_QUERY_SET_DESCRIPTOR_INIT;
        queries.type = WGPUQueryType_Timestamp;
        queries.count = 2 * MOST_TIMED;
        querySet = wgpuDeviceCreateQuerySet(device, &queries);
        WGPUBufferDescriptor info = WGPU_BUFFER_DESCRIPTOR_INIT;
        info.usage = WGPUBufferUsage_QueryResolve | WGPUBufferUsage_CopySrc;
        info.size = 2 * MOST_TIMED * sizeof(uint64_t);
        resolved = wgpuDeviceCreateBuffer(device, &info);
#ifndef __EMSCRIPTEN__
        tick = wgpuQueueGetTimestampPeriod(queue); // (wgpu-native gives ticks; browsers nanoseconds)
#endif
    }
    programs.assign(GpuPhysics::PROGRAMS, Program{});
    for (int p = 0; p < GpuPhysics::PROGRAMS; p++)
    {
        if (pruned[p].source.empty())
            continue;
        for (const auto &[binding, writable] : pruned[p].bindings)
            programs[p].bindings.push_back({static_cast<GpuBuffer>(binding), writable});
        if (!build(p, pruned[p].source))
            return false;
    }
    return true;
}

// A program's pipeline: its module, its buffers' layout (group 0) and the
// uniforms' (group 1), errors caught in a scope and said.
bool WebGpuDevice::build(int p, const std::string &source)
{
    const char *name = GpuPhysics::programName(p);
    wgpuDevicePushErrorScope(device, WGPUErrorFilter_Validation);
    WGPUShaderSourceWGSL wgsl = WGPU_SHADER_SOURCE_WGSL_INIT;
    wgsl.code = view(source);
    WGPUShaderModuleDescriptor moduleInfo = WGPU_SHADER_MODULE_DESCRIPTOR_INIT;
    moduleInfo.nextInChain = &wgsl.chain;
    moduleInfo.label = view(name);
    WGPUShaderModule module = wgpuDeviceCreateShaderModule(device, &moduleInfo);

    std::vector<WGPUBindGroupLayoutEntry> entries;
    for (const auto &[b, writable] : programs[p].bindings)
    {
        WGPUBindGroupLayoutEntry entry = WGPU_BIND_GROUP_LAYOUT_ENTRY_INIT;
        entry.binding = static_cast<uint32_t>(b);
        entry.visibility = WGPUShaderStage_Compute;
        entry.buffer.type = writable ? WGPUBufferBindingType_Storage : WGPUBufferBindingType_ReadOnlyStorage;
        entries.push_back(entry);
    }
    WGPUBindGroupLayoutDescriptor layoutInfo = WGPU_BIND_GROUP_LAYOUT_DESCRIPTOR_INIT;
    layoutInfo.label = view(name);
    layoutInfo.entryCount = entries.size();
    layoutInfo.entries = entries.data();
    programs[p].layout = wgpuDeviceCreateBindGroupLayout(device, &layoutInfo);
    const WGPUBindGroupLayout groups[2] = {programs[p].layout, uniformLayout};
    WGPUPipelineLayoutDescriptor pipelineLayoutInfo = WGPU_PIPELINE_LAYOUT_DESCRIPTOR_INIT;
    pipelineLayoutInfo.bindGroupLayoutCount = 2;
    pipelineLayoutInfo.bindGroupLayouts = groups;
    WGPUPipelineLayout pipelineLayout = wgpuDeviceCreatePipelineLayout(device, &pipelineLayoutInfo);
    WGPUComputePipelineDescriptor pipelineInfo = WGPU_COMPUTE_PIPELINE_DESCRIPTOR_INIT;
    pipelineInfo.label = view(name);
    pipelineInfo.layout = pipelineLayout;
    pipelineInfo.compute.module = module;
    pipelineInfo.compute.entryPoint = view("main");
    programs[p].pipeline = wgpuDeviceCreateComputePipeline(device, &pipelineInfo);
    wgpuPipelineLayoutRelease(pipelineLayout);
    wgpuShaderModuleRelease(module);

    ScopeResult result;
    WGPUPopErrorScopeCallbackInfo callback = WGPU_POP_ERROR_SCOPE_CALLBACK_INFO_INIT;
    callback.mode = WGPUCallbackMode_AllowProcessEvents;
    callback.callback = scopePopped;
    callback.userdata1 = &result;
    const WGPUFuture future = wgpuDevicePopErrorScope(device, callback);
#ifdef __EMSCRIPTEN__
    WGPUFutureWaitInfo info{future, false};
    wgpuInstanceWaitAny(instance, 1, &info, UINT64_MAX);
#else
    (void)future;
    for (int tries = 0; !result.done && tries < 1000; tries++)
    {
        wgpuDevicePoll(device, true, nullptr);
        wgpuInstanceProcessEvents(instance);
    }
#endif
    if (result.failed || !programs[p].pipeline)
    {
        fprintf(stderr, "WebGPU: the %s program: %s\n", name, result.message.c_str());
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// make, fill, reserve, write — see GpuDevice. A buffer is made at least
// 4 KB (a binding must hold one of its type's records, the largest a
// particle's neighbours: 1 KB) and a multiple of 4 bytes; made anew, the
// bind groups using it are made again.
// ---------------------------------------------------------------------------
void WebGpuDevice::make(GpuBuffer b, size_t bytes)
{
    if (buffers[b])
        wgpuBufferRelease(buffers[b]);
    capacities[b] = std::max<size_t>(bytes, 4);
    WGPUBufferDescriptor info = WGPU_BUFFER_DESCRIPTOR_INIT;
    info.usage = WGPUBufferUsage_Storage | WGPUBufferUsage_CopyDst | WGPUBufferUsage_CopySrc |
                 (b == BODY_VERTICES ? WGPUBufferUsage_Vertex : WGPUBufferUsage_None);
    info.size = std::max<size_t>((capacities[b] + 3) / 4 * 4, 4096);
    buffers[b] = wgpuDeviceCreateBuffer(device, &info);
    generation++;
}

void WebGpuDevice::fill(GpuBuffer b, const void *data, size_t bytes)
{
    if (!buffers[b] || bytes > capacities[b])
        make(b, bytes);
    if (bytes > 0)
        wgpuQueueWriteBuffer(queue, buffers[b], 0, data, (bytes + 3) / 4 * 4);
}

void WebGpuDevice::reserve(GpuBuffer b, size_t bytes)
{
    if (!buffers[b] || bytes > capacities[b])
        make(b, bytes);
}

void WebGpuDevice::write(GpuBuffer b, size_t offset, const void *data, size_t bytes)
{
    if (bytes > 0)
        wgpuQueueWriteBuffer(queue, buffers[b], offset, data, bytes);
}

// ---------------------------------------------------------------------------
// begin, dispatch, end — see GpuDevice: a run one compute pass, each
// dispatch its uniforms in a slot of their buffer (written with the run,
// before it is sent). A run with more dispatches than slots is sent in
// parts, the buffer made bigger between.
// ---------------------------------------------------------------------------
// The uniforms' buffer made (again) with room for `count` dispatches.
void WebGpuDevice::makeUniforms(size_t count)
{
    if (uniformGroup)
        wgpuBindGroupRelease(uniformGroup);
    if (uniformBuffer)
        wgpuBufferRelease(uniformBuffer);
    uniformSlots = count;
    WGPUBufferDescriptor info = WGPU_BUFFER_DESCRIPTOR_INIT;
    info.usage = WGPUBufferUsage_Uniform | WGPUBufferUsage_CopyDst;
    info.size = uniformSlots * UNIFORM_SLOT;
    uniformBuffer = wgpuDeviceCreateBuffer(device, &info);
    WGPUBindGroupEntry entry = WGPU_BIND_GROUP_ENTRY_INIT;
    entry.binding = 0;
    entry.buffer = uniformBuffer;
    entry.size = UNIFORM_SLOT; // (the physics' read the first 96 bytes, the bodies' drawing more)
    WGPUBindGroupDescriptor group = WGPU_BIND_GROUP_DESCRIPTOR_INIT;
    group.layout = uniformLayout;
    group.entryCount = 1;
    group.entries = &entry;
    uniformGroup = wgpuDeviceCreateBindGroup(device, &group);
}

// The run's compute pass begun; timed, its start and end written to the
// next two queries.
void WebGpuDevice::openPass(bool timed)
{
    WGPUComputePassDescriptor info = WGPU_COMPUTE_PASS_DESCRIPTOR_INIT;
    WGPUPassTimestampWrites writes = WGPU_PASS_TIMESTAMP_WRITES_INIT;
    if (timed)
    {
        writes.querySet = querySet;
        writes.beginningOfPassWriteIndex = static_cast<uint32_t>(2 * timedPasses);
        writes.endOfPassWriteIndex = static_cast<uint32_t>(2 * timedPasses + 1);
        info.timestampWrites = &writes;
        timedPasses++;
    }
    pass = wgpuCommandEncoderBeginComputePass(encoder, &info);
}

// A run: one pass, timed if its time is wanted and the last one's has been
// read (the timestamps' slot free); with profile no pass yet (each dispatch
// opens its own).
void WebGpuDevice::begin()
{
    if (!uniformBuffer)
        makeUniforms(1024);
    encoder = wgpuDeviceCreateCommandEncoder(device, nullptr);
    runUniforms.clear();
    timedPasses = 0;
    timedPrograms.clear();
    timingRun = timestamps && (profile || (timing && !slots[TIMES].asked));
    if (!profile)
        openPass(timingRun);
}

void WebGpuDevice::dispatch(int program, size_t groups, const GpuUniforms &u)
{
    dispatchWith(program, groups, &u, sizeof u);
}

void WebGpuDevice::dispatchWith(int program, size_t groups, const void *uniforms, size_t bytes)
{
    if (groups == 0)
        return;
    Program &p = programs[program];
    if (!p.pipeline)
        return;
    if (runUniforms.size() / UNIFORM_SLOT == uniformSlots)
    {
        end();
        makeUniforms(2 * uniformSlots);
        begin();
    }
    if (p.madeAt != generation)
    {
        if (p.group)
            wgpuBindGroupRelease(p.group);
        std::vector<WGPUBindGroupEntry> entries;
        for (const auto &[b, writable] : p.bindings)
        {
            if (!buffers[b])
                make(b, 4);
            WGPUBindGroupEntry entry = WGPU_BIND_GROUP_ENTRY_INIT;
            entry.binding = static_cast<uint32_t>(b);
            entry.buffer = buffers[b];
            entry.size = WGPU_WHOLE_SIZE;
            entries.push_back(entry);
        }
        WGPUBindGroupDescriptor group = WGPU_BIND_GROUP_DESCRIPTOR_INIT;
        group.layout = p.layout;
        group.entryCount = entries.size();
        group.entries = entries.data();
        p.group = wgpuDeviceCreateBindGroup(device, &group);
        p.madeAt = generation;
    }
    if (profile && timedPasses == MOST_TIMED)
    {
        end();
        begin();
    }
    const uint32_t offset = static_cast<uint32_t>(runUniforms.size());
    runUniforms.resize(runUniforms.size() + UNIFORM_SLOT, 0);
    std::memcpy(runUniforms.data() + offset, uniforms, std::min(bytes, UNIFORM_SLOT));
    if (profile)
    {
        openPass(timingRun);
        timedPrograms.push_back(program);
    }
    wgpuComputePassEncoderSetPipeline(pass, p.pipeline);
    wgpuComputePassEncoderSetBindGroup(pass, 0, p.group, 0, nullptr);
    wgpuComputePassEncoderSetBindGroup(pass, 1, uniformGroup, 1, &offset);
    wgpuComputePassEncoderDispatchWorkgroups(pass, static_cast<uint32_t>(groups), 1, 1);
    if (profile)
    {
        wgpuComputePassEncoderEnd(pass);
        wgpuComputePassEncoderRelease(pass);
        pass = nullptr;
    }
}

// The run sent; its timestamps resolved and copied out with it (read at
// once with profile, else when back: collectTimes).
void WebGpuDevice::end()
{
    if (pass)
    {
        wgpuComputePassEncoderEnd(pass);
        wgpuComputePassEncoderRelease(pass);
        pass = nullptr;
    }
    if (!runUniforms.empty())
        wgpuQueueWriteBuffer(queue, uniformBuffer, 0, runUniforms.data(), runUniforms.size());
    Slot &times = slots[TIMES];
    const size_t timeBytes = 2 * static_cast<size_t>(timedPasses) * sizeof(uint64_t);
    if (timedPasses > 0)
    {
        unmap(TIMES);
        if (!times.buffer)
        {
            WGPUBufferDescriptor info = WGPU_BUFFER_DESCRIPTOR_INIT;
            info.usage = WGPUBufferUsage_MapRead | WGPUBufferUsage_CopyDst;
            info.size = times.bytes = 2 * MOST_TIMED * sizeof(uint64_t);
            times.buffer = wgpuDeviceCreateBuffer(device, &info);
        }
        wgpuCommandEncoderResolveQuerySet(encoder, querySet, 0, static_cast<uint32_t>(2 * timedPasses), resolved, 0);
        wgpuCommandEncoderCopyBufferToBuffer(encoder, resolved, 0, times.buffer, 0, timeBytes);
    }
    WGPUCommandBuffer commands = wgpuCommandEncoderFinish(encoder, nullptr);
    wgpuCommandEncoderRelease(encoder);
    encoder = nullptr;
#ifdef __EMSCRIPTEN__
    wgpuQueueSubmit(queue, 1, &commands);
#else
    times.submission = wgpuQueueSubmitForIndex(queue, 1, &commands);
#endif
    wgpuCommandBufferRelease(commands);
    if (timedPasses == 0)
        return;
    ask(TIMES, timeBytes);
    if (!profile)
        return;
    std::vector<uint64_t> stamps(2 * static_cast<size_t>(timedPasses));
    if (read(TIMES, 0, stamps.data(), timeBytes))
        for (int k = 0; k < timedPasses; k++)
        {
            profileMs[timedPrograms[k]] += static_cast<double>(stamps[2 * k + 1] - stamps[2 * k]) * tick * 1e-6;
            profileCount[timedPrograms[k]]++;
        }
    unmap(TIMES);
}

// ---------------------------------------------------------------------------
// draw — see GpuDevice: the draw program's three passes in one run, each
// slot the uniforms and then the look (DrawLook in webgpu_shaders.cpp, in
// its order).
// ---------------------------------------------------------------------------
bool WebGpuDevice::draw(const BodyDrawer::Look &look, const GpuUniforms &u, int distanceCount, int filledCount,
                        const size_t threads[DRAW_PASSES])
{
    if (!programs[GpuPhysics::DRAW].pipeline)
        return false;
    struct Slot
    {
        GpuUniforms u;
        int32_t unused;
        int32_t drawPass, distanceCount, filledCount, sampling, dotCorners, coreCorners;
        float eye[3], right[3], up[3], back[3], blood[3];
        float outlineShare, outlinePixels, calm, focal, nearZ, lift, linePixels, dotPixels, bodyLift, layerStep,
            haloShade, coreShare, joinShare;
        int32_t skinShapes, skinTriangles;
        float ambient, tear, discShare, solidLift;
    } slot{};
    static_assert(sizeof(Slot) <= UNIFORM_SLOT, "the look fits a uniform slot");
    slot.u = u;
    slot.distanceCount = distanceCount;
    slot.filledCount = filledCount;
    slot.sampling = look.sampling;
    slot.dotCorners = look.dotCorners;
    slot.coreCorners = look.coreCorners;
    auto put = [](float out[3], glm::vec3 v) { out[0] = v.x, out[1] = v.y, out[2] = v.z; };
    put(slot.eye, look.cam.eye);
    put(slot.right, look.cam.right);
    put(slot.up, look.cam.up);
    put(slot.back, look.cam.back);
    put(slot.blood, glm::vec3(look.blood.r, look.blood.g, look.blood.b) / 255.0f);
    slot.outlineShare = look.outlineShare;
    slot.outlinePixels = look.outlinePixels;
    slot.calm = look.calm;
    slot.focal = look.cam.focal;
    slot.nearZ = look.cam.nearZ;
    slot.lift = look.lift;
    slot.linePixels = look.linePixels;
    slot.dotPixels = look.dotPixels;
    slot.bodyLift = look.bodyLift;
    slot.layerStep = look.layerStep;
    slot.haloShade = look.haloShade;
    slot.coreShare = look.coreShare;
    slot.joinShare = look.joinShare;
    slot.skinShapes = look.skins ? static_cast<int32_t>(look.skins->shapes.size()) : 0;
    slot.skinTriangles = look.skins ? static_cast<int32_t>(look.skins->triangles.size()) : 0;
    slot.ambient = look.ambient;
    slot.tear = SkinSheet::TEAR;
    slot.discShare = look.discShare;
    slot.solidLift = look.solidLift;
    begin();
    for (int pass = 0; pass < DRAW_PASSES; pass++)
    {
        slot.drawPass = pass;
        dispatchWith(GpuPhysics::DRAW, (threads[pass] + 127) / 128, &slot, sizeof slot);
    }
    end();
    return true;
}

// ---------------------------------------------------------------------------
// collectTimes — see GpuDevice: the last timed run's time, if it is back.
// ---------------------------------------------------------------------------
void WebGpuDevice::collectTimes(double &ms, long &runs)
{
    if (profile || !slots[TIMES].asked || !ready(TIMES))
        return;
    uint64_t stamps[2];
    if (read(TIMES, 0, stamps, sizeof stamps))
    {
        ms += static_cast<double>(stamps[1] - stamps[0]) * tick * 1e-6;
        runs++;
    }
    unmap(TIMES);
}

// ---------------------------------------------------------------------------
// copy, ready, read, drop, readNow — see GpuDevice: a slot a buffer to
// map, copied into and then asked for (mapAsync); read waits for it
// (wgpu-native: polling the device; on the web: the instance's WaitAny,
// which yields to the browser). Each ask has a ticket, so a mapping given
// up (unmapped before it came) says nothing to the next. On the desktop a
// slot waits for its copy's submission alone (wgpu-native's submission
// index), as OpenGL waits for the copy's fence.
// ---------------------------------------------------------------------------
void WebGpuDevice::copy(int slot, const std::vector<std::pair<GpuBuffer, size_t>> &parts)
{
    unmap(slot);
    sweep();
    Slot &s = slots[slot];
    size_t total = 0;
    for (const auto &part : parts)
        total += (part.second + 3) / 4 * 4;
    const size_t bytes = std::max<size_t>(total, 4);
    if (!s.buffer || s.bytes < bytes)
    {
        if (s.buffer)
            wgpuBufferRelease(s.buffer);
        WGPUBufferDescriptor info = WGPU_BUFFER_DESCRIPTOR_INIT;
        info.usage = WGPUBufferUsage_MapRead | WGPUBufferUsage_CopyDst;
        info.size = bytes;
        s.buffer = wgpuDeviceCreateBuffer(device, &info);
        s.bytes = bytes;
    }
    WGPUCommandEncoder copier = wgpuDeviceCreateCommandEncoder(device, nullptr);
    size_t at = 0;
    for (const auto &[b, size] : parts)
    {
        const size_t rounded = (size + 3) / 4 * 4;
        if (rounded > 0 && buffers[b])
            wgpuCommandEncoderCopyBufferToBuffer(copier, buffers[b], 0, s.buffer, at, rounded);
        at += rounded;
    }
    WGPUCommandBuffer commands = wgpuCommandEncoderFinish(copier, nullptr);
    wgpuCommandEncoderRelease(copier);
#ifdef __EMSCRIPTEN__
    wgpuQueueSubmit(queue, 1, &commands);
#else
    s.submission = wgpuQueueSubmitForIndex(queue, 1, &commands);
#endif
    wgpuCommandBufferRelease(commands);
    ask(slot, bytes);
}

// A slot's buffer asked for (its first bytes).
void WebGpuDevice::ask(int slot, size_t bytes)
{
    static long tickets = 0;
    Slot &s = slots[slot];
    s.asked = true;
    s.mapped = s.failed = false;
    s.used = bytes;
    MapTicket *ticket = new MapTicket{&s.mapped, &s.failed, ++tickets, nullptr};
    s.ticket = ticket->ticket;
    ticket->current = &s.ticket;
    WGPUBufferMapCallbackInfo callback = WGPU_BUFFER_MAP_CALLBACK_INFO_INIT;
    callback.mode = WGPUCallbackMode_AllowProcessEvents;
    callback.callback = [](WGPUMapAsyncStatus status, WGPUStringView, void *userdata1, void *) {
        MapTicket *t = static_cast<MapTicket *>(userdata1);
        if (*t->current == t->ticket)
        {
            *t->mapped = status == WGPUMapAsyncStatus_Success;
            *t->failed = status != WGPUMapAsyncStatus_Success;
        }
        delete t;
    };
    callback.userdata1 = ticket;
    s.future = wgpuBufferMapAsync(s.buffer, WGPUMapMode_Read, 0, bytes, callback);
}

// Whether the slot's buffer came back, waiting for it.
bool WebGpuDevice::wait(int slot)
{
    Slot &s = slots[slot];
    if (!s.asked)
        return false;
#ifdef __EMSCRIPTEN__
    if (!s.mapped && !s.failed)
    {
        WGPUFutureWaitInfo info{s.future, false};
        wgpuInstanceWaitAny(instance, 1, &info, UINT64_MAX);
    }
#else
    // Waiting for the copy's own submission, not the queue's last (a step
    // sent after it may still run: nothing waits for that).
    while (!s.mapped && !s.failed)
    {
        wgpuDevicePoll(device, true, &s.submission);
        wgpuInstanceProcessEvents(instance);
    }
#endif
    return s.mapped;
}

bool WebGpuDevice::ready(int slot)
{
    Slot &s = slots[slot];
    if (!s.asked)
        return false;
#ifndef __EMSCRIPTEN__
    wgpuDevicePoll(device, false, nullptr);
#endif
    wgpuInstanceProcessEvents(instance);
    return s.mapped;
}

bool WebGpuDevice::read(int slot, size_t offset, void *out, size_t bytes)
{
    Slot &s = slots[slot];
    if (!wait(slot))
        return false;
    if (bytes == 0)
        return true;
    // The mapped range asked for once a mapping (the browser's WebGPU gives
    // a range once: asked again, it refuses).
    if (!s.data)
        s.data = static_cast<const uint8_t *>(wgpuBufferGetConstMappedRange(s.buffer, 0, s.used));
    if (!s.data || offset + bytes > s.used)
        return false;
    std::memcpy(out, s.data + offset, bytes);
    return true;
}

void WebGpuDevice::unmap(int slot)
{
    Slot &s = slots[slot];
#ifdef __EMSCRIPTEN__
    const bool pending = s.asked && !s.mapped && !s.failed && s.buffer;
#else
    const bool pending = false;
#endif
    if (pending) // retired (see the header)
    {
        retired.push_back(s.buffer);
        s.buffer = nullptr;
        s.bytes = 0;
    }
    else if (s.asked)
        wgpuBufferUnmap(s.buffer);
    s.asked = s.mapped = s.failed = false;
    s.ticket = 0;
    s.data = nullptr;
}

void WebGpuDevice::drop(int slot) { unmap(slot); }

void WebGpuDevice::readNow(GpuBuffer b, void *out, size_t bytes)
{
    if (bytes == 0)
        return;
    copy(NOW, {{b, bytes}});
    read(NOW, 0, out, bytes);
    unmap(NOW);
}

// The retired buffers whose mappings have settled let go (one mapped
// unmapped first).
void WebGpuDevice::sweep()
{
    for (size_t k = 0; k < retired.size();)
    {
        const WGPUBufferMapState state = wgpuBufferGetMapState(retired[k]);
        if (state == WGPUBufferMapState_Pending)
        {
            k++;
            continue;
        }
        if (state == WGPUBufferMapState_Mapped)
            wgpuBufferUnmap(retired[k]);
        wgpuBufferRelease(retired[k]);
        retired[k] = retired.back();
        retired.pop_back();
    }
}

WebGpuDevice::~WebGpuDevice()
{
    for (int s = 0; s < SLOTS; s++)
        unmap(s);
    wgpuInstanceProcessEvents(instance); // (the mappings given up say so while the slots are here)
    for (int s = 0; s < SLOTS; s++)
        if (slots[s].buffer)
            wgpuBufferRelease(slots[s].buffer);
    for (WGPUBuffer b : retired)
        wgpuBufferRelease(b);
    for (Program &p : programs)
    {
        if (p.group)
            wgpuBindGroupRelease(p.group);
        if (p.layout)
            wgpuBindGroupLayoutRelease(p.layout);
        if (p.pipeline)
            wgpuComputePipelineRelease(p.pipeline);
    }
    for (WGPUBuffer b : buffers)
        if (b)
            wgpuBufferRelease(b);
    if (uniformGroup)
        wgpuBindGroupRelease(uniformGroup);
    if (uniformBuffer)
        wgpuBufferRelease(uniformBuffer);
    if (uniformLayout)
        wgpuBindGroupLayoutRelease(uniformLayout);
    if (querySet)
        wgpuQuerySetRelease(querySet);
    if (resolved)
        wgpuBufferRelease(resolved);
    wgpuQueueRelease(queue);
}

} // namespace mobius
