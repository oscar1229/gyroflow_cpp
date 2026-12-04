// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/vulkan_display.hpp"
#include "mapping/rolling_shutter.hpp"
#include <SDL.h>
#include <SDL_vulkan.h>
#include <vulkan/vulkan.hpp>
extern "C" {
#include <libavutil/frame.h>
}
#include "remap_spv.hpp"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <optional>
#include <thread>

namespace eis {
namespace {

using Clock = std::chrono::steady_clock;
using Usage = vk::BufferUsageFlagBits;
using Memory = vk::MemoryPropertyFlagBits;

struct VideoSubsystem {
    VideoSubsystem() {
        if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0)
            throw std::runtime_error(std::string("SDL video: ") + SDL_GetError());
    }

    ~VideoSubsystem() { SDL_QuitSubSystem(SDL_INIT_VIDEO); }
};

struct Buffer {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer handle;
};

// Layout also declared in remap.comp. Every vec4 starts at a 16-byte boundary.
struct FrameParams {
    int input_size[2], surface_size[2];
    float output_size[2], virtual_height, fov;
    float lens[4], distortion[4], field_limit;
    int row_count, bgra, full_range;
    float kr_kb[2];
};
static_assert(sizeof(FrameParams) == 88 && offsetof(FrameParams, lens) == 32);

bool is_bgra(vk::Format f) {
    return f == vk::Format::eB8G8R8A8Unorm || f == vk::Format::eB8G8R8A8Srgb;
}

} // namespace

struct VulkanDisplay::Impl {
    VideoSubsystem video;
    std::unique_ptr<SDL_Window, decltype(&SDL_DestroyWindow)> window{nullptr, SDL_DestroyWindow};
    vk::UniqueInstance instance;
    vk::UniqueSurfaceKHR surface;
    vk::PhysicalDevice gpu;
    uint32_t family = 0;
    vk::UniqueDevice device;
    vk::Queue queue;
    vk::UniqueDescriptorSetLayout set_layout;
    vk::UniquePipelineLayout layout;
    vk::UniquePipeline pipeline;
    vk::UniquePipeline conversion;
    vk::UniqueQueryPool timestamps;
    uint32_t timestamp_bits = 0;
    double timestamp_ns = 0;
    vk::UniqueDescriptorPool descriptors;
    vk::DescriptorSet set;
    vk::UniqueCommandPool commands;
    vk::CommandBuffer cmd;
    vk::UniqueFence fence;
    vk::UniqueSemaphore acquired;
    vk::UniqueSwapchainKHR swapchain;
    std::vector<vk::Image> images;
    std::vector<vk::UniqueSemaphore> rendered;
    Buffer source, rotations, pixels, sampled_yuv;
    uint8_t *source_bytes = nullptr;
    float *row_data = nullptr;
    FrameParams params{};
    std::optional<Clock::time_point> start;
    bool open = true, rebuild = true;

    void init(const Config &c, bool profile);
    void select_device();
    Buffer buffer(vk::DeviceSize size, vk::BufferUsageFlags usage, vk::MemoryPropertyFlags flags);
    bool prepare_swapchain();
    bool events();
    bool draw(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
              std::optional<double> &remap_ms);
    void record(uint32_t index);

    ~Impl() {
        if (device) {
            vkDeviceWaitIdle(*device);
            if (source_bytes)
                device->unmapMemory(*source.memory);
            if (row_data)
                device->unmapMemory(*rotations.memory);
        }
    }
};

void VulkanDisplay::Impl::select_device() {
    int best = -1;
    for (auto candidate : instance->enumeratePhysicalDevices()) {
        auto extensions = candidate.enumerateDeviceExtensionProperties();
        if (std::none_of(extensions.begin(), extensions.end(), [](const auto &ext) {
                return std::strcmp(ext.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0;
            }))
            continue;
        auto queues = candidate.getQueueFamilyProperties();
        auto type = candidate.getProperties().deviceType;
        int rank = type == vk::PhysicalDeviceType::eDiscreteGpu ? 3 :
                   type == vk::PhysicalDeviceType::eIntegratedGpu ? 2 : 1;
        if (rank <= best)
            continue;
        for (uint32_t i = 0; i < queues.size(); ++i) {
            if ((queues[i].queueFlags & vk::QueueFlagBits::eCompute) &&
                candidate.getSurfaceSupportKHR(i, *surface) &&
                (candidate.getSurfaceCapabilitiesKHR(*surface).supportedUsageFlags &
                 vk::ImageUsageFlagBits::eTransferDst)) {
                gpu = candidate;
                family = i;
                best = rank;
                break;
            }
        }
    }
    if (!gpu)
        throw std::runtime_error("No Vulkan device supports compute and presentation to this window");
    std::cerr << "Vulkan display: " << gpu.getProperties().deviceName << '\n';
}

Buffer VulkanDisplay::Impl::buffer(vk::DeviceSize size, vk::BufferUsageFlags usage,
                                    vk::MemoryPropertyFlags flags) {
    if (size > gpu.getProperties().limits.maxStorageBufferRange)
        throw std::runtime_error("Frame exceeds the Vulkan device storage buffer limit");
    Buffer b;
    b.handle = device->createBufferUnique({{}, size, usage});
    auto req = device->getBufferMemoryRequirements(*b.handle);
    auto properties = gpu.getMemoryProperties();
    for (uint32_t i = 0; i < properties.memoryTypeCount; ++i) {
        if ((req.memoryTypeBits & (1u << i)) && (properties.memoryTypes[i].propertyFlags & flags) == flags) {
            b.memory = device->allocateMemoryUnique({req.size, i});
            device->bindBufferMemory(*b.handle, *b.memory, 0);
            return b;
        }
    }
    throw std::runtime_error("No suitable Vulkan memory for video buffers");
}

void VulkanDisplay::Impl::init(const Config &c, bool profile) {
    window.reset(SDL_CreateWindow("Gyroflow - Vulkan", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  c.output_width, c.output_height,
                                  SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI));
    if (!window)
        throw std::runtime_error(std::string("Create Vulkan window: ") + SDL_GetError());
    unsigned count = 0;
    if (!SDL_Vulkan_GetInstanceExtensions(window.get(), &count, nullptr))
        throw std::runtime_error(SDL_GetError());
    std::vector<const char *> extensions(count);
    if (!SDL_Vulkan_GetInstanceExtensions(window.get(), &count, extensions.data()))
        throw std::runtime_error(SDL_GetError());
    vk::InstanceCreateInfo instance_info;
    instance_info.setPEnabledExtensionNames(extensions);
    instance = vk::createInstanceUnique(instance_info);
    VkSurfaceKHR raw;
    if (!SDL_Vulkan_CreateSurface(window.get(), *instance, &raw))
        throw std::runtime_error(std::string("Create Vulkan surface: ") + SDL_GetError());
    surface = vk::UniqueSurfaceKHR(raw, {*instance});
    select_device();

    float priority = 1;
    vk::DeviceQueueCreateInfo queue_info({}, family, 1, &priority);
    const char *swap_ext = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
    device = gpu.createDeviceUnique(vk::DeviceCreateInfo().setQueueCreateInfos(queue_info)
                                        .setPEnabledExtensionNames(swap_ext));
    queue = device->getQueue(family, 0);

    auto compute = vk::ShaderStageFlagBits::eCompute;
    auto storage = vk::DescriptorType::eStorageBuffer;
    std::array<vk::DescriptorSetLayoutBinding, 4> bindings;
    for (uint32_t i = 0; i < bindings.size(); ++i)
        bindings[i] = vk::DescriptorSetLayoutBinding(i, storage, 1, compute);
    set_layout = device->createDescriptorSetLayoutUnique({{}, bindings});
    vk::PushConstantRange constants(compute, 0, sizeof(params));
    layout = device->createPipelineLayoutUnique({{}, *set_layout, constants});
    auto shader = device->createShaderModuleUnique({{}, sizeof(remap_spv), remap_spv});
    vk::PipelineShaderStageCreateInfo stage({}, compute, *shader, "main");
    timestamp_bits = gpu.getQueueFamilyProperties()[family].timestampValidBits;
    timestamp_ns = gpu.getProperties().limits.timestampPeriod;
    if (profile && timestamp_bits) {
        timestamps = device->createQueryPoolUnique({{}, vk::QueryType::eTimestamp, 2});
        vk::SpecializationMapEntry entry(0, 0, sizeof(int));
        int pass = 1;
        vk::SpecializationInfo specialization(1, &entry, sizeof(pass), &pass);
        stage.pSpecializationInfo = &specialization;
        pipeline = device->createComputePipelineUnique({}, {{}, stage, *layout}).value;
        pass = 2;
        conversion = device->createComputePipelineUnique({}, {{}, stage, *layout}).value;
    } else {
        pipeline = device->createComputePipelineUnique({}, {{}, stage, *layout}).value;
    }
    vk::DescriptorPoolSize pool_size(storage, bindings.size());
    descriptors = device->createDescriptorPoolUnique({{}, 1, pool_size});
    set = device->allocateDescriptorSets({*descriptors, *set_layout}).front();
    commands = device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer, family});
    cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1}).front();
    fence = device->createFenceUnique({vk::FenceCreateFlagBits::eSignaled});
    acquired = device->createSemaphoreUnique({});

    auto host = Memory::eHostVisible | Memory::eHostCoherent;
    size_t bytes = size_t(c.input_width) * c.input_height +
                   2 * size_t((c.input_width + 1) / 2) * ((c.input_height + 1) / 2);
    source = buffer((bytes + 3) / 4 * 4, Usage::eStorageBuffer, host);
    rotations = buffer(c.input_height * 12 * sizeof(float), Usage::eStorageBuffer, host);
    source_bytes = static_cast<uint8_t *>(device->mapMemory(*source.memory, 0, VK_WHOLE_SIZE));
    row_data = static_cast<float *>(device->mapMemory(*rotations.memory, 0, VK_WHOLE_SIZE));

    params = {{c.input_width, c.input_height}, {}, {float(c.output_width), float(c.output_height)},
              float(virtual_height(c)), 1.0f, {float(c.fx), float(c.fy), float(c.cx), float(c.cy)},
              {}, float(c.field_limit), 0, 0, 0, {}};
    std::copy(c.distortion.begin(), c.distortion.end(), params.distortion);
}

bool VulkanDisplay::Impl::events() {
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
        if (event.type == SDL_QUIT ||
            (event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_CLOSE) ||
            (event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_ESCAPE))
            open = false;
        if (event.type == SDL_WINDOWEVENT && event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED)
            rebuild = true;
    }
    return open;
}

bool VulkanDisplay::Impl::prepare_swapchain() {
    int w, h;
    SDL_Vulkan_GetDrawableSize(window.get(), &w, &h);
    auto caps = gpu.getSurfaceCapabilitiesKHR(*surface);
    if (w <= 0 || h <= 0 || !caps.currentExtent.width || !caps.currentExtent.height ||
        (SDL_GetWindowFlags(window.get()) & SDL_WINDOW_MINIMIZED))
        return false;

    vk::Extent2D extent = caps.currentExtent;
    if (extent.width == UINT32_MAX) {
        extent.width = std::clamp(uint32_t(w), caps.minImageExtent.width, caps.maxImageExtent.width);
        extent.height = std::clamp(uint32_t(h), caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    auto formats = gpu.getSurfaceFormatsKHR(*surface);
    auto format = std::find_if(formats.begin(), formats.end(), [](auto f) {
        return f.colorSpace == vk::ColorSpaceKHR::eSrgbNonlinear &&
               (is_bgra(f.format) || f.format == vk::Format::eR8G8B8A8Unorm || f.format == vk::Format::eR8G8B8A8Srgb);
    });
    if (format == formats.end())
        throw std::runtime_error("Vulkan window requires an 8-bit RGBA or BGRA surface");
    auto alpha = vk::CompositeAlphaFlagBitsKHR::eOpaque;
    if (!(caps.supportedCompositeAlpha & alpha)) {
        auto bits = VkCompositeAlphaFlagsKHR(caps.supportedCompositeAlpha);
        alpha = static_cast<vk::CompositeAlphaFlagBitsKHR>(bits & (0u - bits));
    }
    auto count = std::max(2u, caps.minImageCount);
    if (caps.maxImageCount)
        count = std::min(count, caps.maxImageCount);

    device->waitIdle();
    vk::SwapchainCreateInfoKHR info({}, *surface, count, format->format, format->colorSpace,
                                    extent, 1, vk::ImageUsageFlagBits::eTransferDst);
    info.setPreTransform(caps.currentTransform).setCompositeAlpha(alpha).setClipped(true)
        .setPresentMode(vk::PresentModeKHR::eFifo).setOldSwapchain(swapchain.get());
    swapchain = device->createSwapchainKHRUnique(info);
    images = device->getSwapchainImagesKHR(*swapchain);
    rendered.clear();
    for (size_t i = 0; i < images.size(); ++i)
        rendered.push_back(device->createSemaphoreUnique({}));

    pixels.handle.reset();
    pixels = buffer(size_t(extent.width) * extent.height * 4, Usage::eStorageBuffer | Usage::eTransferSrc,
                    Memory::eDeviceLocal);
    if (timestamps) {
        sampled_yuv.handle.reset();
        sampled_yuv = buffer(size_t(extent.width) * extent.height * 4 * sizeof(float),
                             Usage::eStorageBuffer, Memory::eDeviceLocal);
    }
    std::array<vk::Buffer, 4> buffers{*source.handle, *rotations.handle, *pixels.handle,
                                      timestamps ? *sampled_yuv.handle : *pixels.handle};
    for (uint32_t i = 0; i < buffers.size(); ++i) {
        vk::DescriptorBufferInfo desc(buffers[i], 0, VK_WHOLE_SIZE);
        vk::WriteDescriptorSet write(set, i, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &desc);
        device->updateDescriptorSets(write, {});
    }
    params.surface_size[0] = extent.width;
    params.surface_size[1] = extent.height;
    params.bgra = is_bgra(format->format);
    rebuild = false;
    return true;
}

void VulkanDisplay::Impl::record(uint32_t index) {
    using Stage = vk::PipelineStageFlagBits;
    using Access = vk::AccessFlagBits;
    using Layout = vk::ImageLayout;
    cmd.reset();
    cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
    cmd.bindPipeline(vk::PipelineBindPoint::eCompute, *pipeline);
    cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, *layout, 0, set, {});
    cmd.pushConstants(*layout, vk::ShaderStageFlagBits::eCompute, 0, sizeof(params), &params);
    const uint32_t groups_x = (params.surface_size[0] + 15) / 16;
    const uint32_t groups_y = (params.surface_size[1] + 15) / 16;
    if (timestamps) {
        cmd.resetQueryPool(*timestamps, 0, 2);
        cmd.writeTimestamp(Stage::eTopOfPipe, *timestamps, 0);
    }
    cmd.dispatch(groups_x, groups_y, 1);
    if (timestamps) {
        cmd.writeTimestamp(Stage::eComputeShader, *timestamps, 1);
        vk::MemoryBarrier sampled(Access::eShaderWrite, Access::eShaderRead);
        cmd.pipelineBarrier(Stage::eComputeShader, Stage::eComputeShader, {}, sampled, {}, {});
        cmd.bindPipeline(vk::PipelineBindPoint::eCompute, *conversion);
        cmd.dispatch(groups_x, groups_y, 1);
    }

    vk::ImageSubresourceRange range(vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1);
    vk::ImageMemoryBarrier image({}, Access::eTransferWrite, Layout::eUndefined, Layout::eTransferDstOptimal,
                                 VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, images[index], range);
    vk::MemoryBarrier computed(Access::eShaderWrite, Access::eTransferRead);
    cmd.pipelineBarrier(Stage::eComputeShader, Stage::eTransfer, {}, computed, {}, image);
    vk::BufferImageCopy copy;
    copy.imageSubresource = vk::ImageSubresourceLayers(vk::ImageAspectFlagBits::eColor, 0, 0, 1);
    copy.imageExtent = vk::Extent3D(params.surface_size[0], params.surface_size[1], 1);
    cmd.copyBufferToImage(*pixels.handle, images[index], Layout::eTransferDstOptimal, copy);
    image.setSrcAccessMask(Access::eTransferWrite).setDstAccessMask({})
         .setOldLayout(Layout::eTransferDstOptimal).setNewLayout(Layout::ePresentSrcKHR);
    cmd.pipelineBarrier(Stage::eTransfer, Stage::eBottomOfPipe, {}, {}, {}, image);
    cmd.end();
}

bool VulkanDisplay::Impl::draw(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                               std::optional<double> &remap_ms) {
    remap_ms.reset();
    if (frame.width != params.input_size[0] || frame.height != params.input_size[1] ||
        (frame.format != AV_PIX_FMT_YUV420P && frame.format != AV_PIX_FMT_YUVJ420P) ||
        rows.empty() || rows.size() > size_t(frame.height))
        throw std::runtime_error("Unsupported Vulkan input frame or row matrices");
    if (device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess)
        throw std::runtime_error("Vulkan frame fence timed out");

    // 复制到输入缓冲区
    auto *dst = source_bytes;
    for (int p = 0; p < 3; ++p) {
        int width = p ? (frame.width + 1) / 2 : frame.width;
        int height = p ? (frame.height + 1) / 2 : frame.height;
        for (int y = 0; y < height; ++y, dst += width)
            std::memcpy(dst, frame.data[p] + ptrdiff_t(y) * frame.linesize[p], width);
    }
    // 矩阵转成着色器布局
    for (size_t i = 0; i < rows.size(); ++i)
        for (int axis = 0; axis < 3; ++axis)
            for (int col = 0; col < 3; ++col)
                row_data[i * 12 + axis * 4 + col] = float(rows[i](axis, col));
    params.row_count = int(rows.size());
    params.fov = float(fov);
    params.full_range = frame.color_range == AVCOL_RANGE_JPEG || frame.format == AV_PIX_FMT_YUVJ420P;
    bool hd = frame.colorspace == AVCOL_SPC_BT709 ||
              (frame.colorspace == AVCOL_SPC_UNSPECIFIED && frame.height >= 720); // 设置系数
    params.kr_kb[0] = hd ? 0.2126f : 0.299f;
    params.kr_kb[1] = hd ? 0.0722f : 0.114f;
    if (frame.colorspace == AVCOL_SPC_BT2020_NCL) {
        params.kr_kb[0] = 0.2627f;
        params.kr_kb[1] = 0.0593f;
    }

    auto offset = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(pts_ms));
    while (events()) {
        if (rebuild && !prepare_swapchain()) {
            SDL_Delay(10);
            continue;
        } // 重建窗口
        if (!start)
            start = Clock::now() - offset;
        auto due = *start + offset; // 对齐时间
        if (Clock::now() < due) {
            std::this_thread::sleep_until(std::min(due, Clock::now() + std::chrono::milliseconds(5)));
            continue;
        }

        // 获得可写图像
        uint32_t index;
        auto result = device->acquireNextImageKHR(*swapchain, 20000000, *acquired, {}, &index);
        if (result == vk::Result::eTimeout || result == vk::Result::eNotReady) // 没拿到图像
            continue;
        if (result == vk::Result::eErrorOutOfDateKHR) { // 交换链失效
            rebuild = true;
            continue;
        }
        if (result != vk::Result::eSuccess && result != vk::Result::eSuboptimalKHR) // 其他不成功情况
            throw std::runtime_error("Acquire Vulkan image: " + vk::to_string(result));
        rebuild = result == vk::Result::eSuboptimalKHR;

        record(index); // 构造提交信息
        vk::PipelineStageFlags wait_stage = vk::PipelineStageFlagBits::eTransfer;
        vk::SubmitInfo submit(*acquired, wait_stage, cmd, *rendered[index]);
        device->resetFences(*fence);
        queue.submit(submit, *fence);
        vk::PresentInfoKHR present(*rendered[index], *swapchain, index);
        result = queue.presentKHR(&present);
        if (result == vk::Result::eErrorOutOfDateKHR) {
            device->waitIdle();
            rebuild = true;
            continue;
        }
        if (result == vk::Result::eSuboptimalKHR)
            rebuild = true;
        else if (result != vk::Result::eSuccess)
            throw std::runtime_error("Present Vulkan image: " + vk::to_string(result));
        // 读取耗时并返回    
        if (timestamps) {
            uint64_t ticks[2];
            // A fence ensures this submission's reset has executed before reading the reused slots.
            if (device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess ||
                device->getQueryPoolResults(*timestamps, 0, 2, sizeof(ticks), ticks, sizeof(uint64_t),
                                            vk::QueryResultFlagBits::e64) != vk::Result::eSuccess)
                throw std::runtime_error("Cannot read Vulkan stabilization timestamps");
            const uint64_t mask = UINT64_MAX >> (64 - timestamp_bits);
            remap_ms = double((ticks[1] - ticks[0]) & mask) * timestamp_ns / 1e6;
        }
        return true;
    }
    return false;
}

VulkanDisplay::VulkanDisplay(const Config &config, bool profile) : impl(std::make_unique<Impl>()) {
    impl->init(config, profile);
}

VulkanDisplay::~VulkanDisplay() = default;

bool VulkanDisplay::is_open() { return impl->events(); }

bool VulkanDisplay::present(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                            std::optional<double> &remap_ms) {
    return impl->draw(frame, rows, fov, pts_ms, remap_ms);
}

} // namespace eis
