// SPDX-License-Identifier: GPL-3.0-or-later
#include "video/vulkan_display.hpp"
#include "pipeline/timing.hpp"
#include "mapping/rolling_shutter.hpp"

#include <SDL.h>
#include <SDL_vulkan.h>
#include <vulkan/vulkan.hpp>
extern "C" {
#include <libavutil/frame.h>
#ifdef __linux__
#include <libavutil/hwcontext_drm.h>
#endif
}
#include "remap_spv.hpp"
#include "texture_remap_spv.hpp"
#include "direct_remap_spv.hpp"
#include "atlas_remap_spv.hpp"
#include "direct_atlas_remap_spv.hpp"
#include "direct_texture_remap_spv.hpp"
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <optional>
#include <thread>
#ifdef __linux__
#include "video/mapped_drm_frame.hpp"
#include <cerrno>
#include <filesystem>  // NOLINT(build/c++17) Required by the C++17 path API.
#include <fcntl.h>
#include <poll.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace eis {
namespace {

using Clock = std::chrono::steady_clock;
using Usage = vk::BufferUsageFlagBits;
using Memory = vk::MemoryPropertyFlagBits;

#ifdef __linux__
// SSH can inherit SDL's Wayland driver selection without the desktop socket name.
void select_local_wayland_display() {
    const char *driver = std::getenv("SDL_VIDEODRIVER");
    if (!std::getenv("SSH_CONNECTION") || std::getenv("WAYLAND_DISPLAY") || std::getenv("WAYLAND_SOCKET") ||
        (driver && std::strcmp(driver, "wayland") != 0) || (!driver && std::getenv("DISPLAY")))
        return;

    const char *runtime = std::getenv("XDG_RUNTIME_DIR");
    const auto uid = geteuid();
    const std::string directory = runtime && *runtime ? runtime : "/run/user/" + std::to_string(uid);
    struct stat info {};
    if (lstat(directory.c_str(), &info) != 0 || !S_ISDIR(info.st_mode) || info.st_uid != uid)
        return;

    std::string display;
    std::error_code error;
    std::filesystem::directory_iterator entry(directory, error), end;
    for (; !error && entry != end; entry.increment(error)) {
        const auto name = entry->path().filename().string();
        if (name.compare(0, 8, "wayland-") != 0 || name.size() == 8 ||
            name.find_first_not_of("0123456789", 8) != std::string::npos)
            continue;
        if (lstat(entry->path().c_str(), &info) != 0 || !S_ISSOCK(info.st_mode) || info.st_uid != uid)
            continue;
        if (!display.empty())
            throw std::runtime_error("Multiple Wayland displays found. Set WAYLAND_DISPLAY to select one.");
        display = name;
    }
    if (error || display.empty())
        return;

    if ((!runtime || !*runtime) && SDL_setenv("XDG_RUNTIME_DIR", directory.c_str(), 1) != 0)
        throw std::runtime_error("Cannot set XDG_RUNTIME_DIR for Wayland");
    if (SDL_setenv("WAYLAND_DISPLAY", display.c_str(), 0) != 0)
        throw std::runtime_error("Cannot set WAYLAND_DISPLAY");
    std::cerr << "SSH preview: using " << directory << '/' << display << '\n';
}
#endif

struct VideoSubsystem {
    VideoSubsystem() {
#ifdef __linux__
        select_local_wayland_display();
#endif
        if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0)
            throw std::runtime_error(std::string("SDL video: ") + SDL_GetError());
    }

    ~VideoSubsystem() { SDL_QuitSubSystem(SDL_INIT_VIDEO); }
};

struct Buffer {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer handle;
};

#ifdef __linux__
constexpr uint32_t yu12 = 'Y' | ('U' << 8) | ('1' << 16) | ('2' << 24); // DRM_FORMAT_YUV420
constexpr auto dma_handle = vk::ExternalMemoryHandleTypeFlagBits::eDmaBufEXT;

// The buffer shader assumes contiguous Y, U and V with no row padding, and
// fetches 32-bit words (including the final, possibly partial word).
vk::DeviceSize packed_yu12_size(const AVDRMFrameDescriptor &d, int w, int h) {
    if (w <= 0 || h <= 0 || d.nb_objects != 1 || d.nb_layers != 1 ||
        d.objects[0].fd < 0 || d.objects[0].format_modifier != 0)
        return 0;
    const auto &l = d.layers[0];
    if (l.format != yu12 || l.nb_planes != 3) return 0;
    uint64_t offset = 0;
    for (int i = 0; i < 3; ++i) {
        const auto &p = l.planes[i];
        const int pitch = i ? w / 2 + w % 2 : w;
        if (p.object_index != 0 || p.offset < 0 || uint64_t(p.offset) != offset || p.pitch != pitch)
            return 0;
        offset += uint64_t(pitch) * (i ? h / 2 + h % 2 : h);
    }
    const uint64_t bytes = (offset + 3) & ~uint64_t(3);
    return bytes <= d.objects[0].size && bytes <= INT32_MAX ? bytes : 0;
}

bool enable_dma_buf(vk::PhysicalDevice gpu, std::vector<const char *> &extensions, bool &buffer_ok, bool &image_ok) {
    if (gpu.getProperties().apiVersion < VK_API_VERSION_1_1) return false;
    const char *required[] = {VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
        VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME, VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME};
    const auto advertised = gpu.enumerateDeviceExtensionProperties();
    for (auto name : required)
        if (std::none_of(advertised.begin(), advertised.end(), [&](const auto &ext) {
            return std::strcmp(ext.extensionName, name) == 0;
        })) return false;
    vk::PhysicalDeviceExternalBufferInfo info({}, Usage::eStorageBuffer, dma_handle);
    const auto mem = gpu.getExternalBufferProperties(info).externalMemoryProperties;
    buffer_ok = bool(mem.externalMemoryFeatures & vk::ExternalMemoryFeatureFlagBits::eImportable) &&
                bool(mem.compatibleHandleTypes & dma_handle);
    vk::PhysicalDeviceExternalImageFormatInfo ext(dma_handle);
    vk::PhysicalDeviceImageFormatInfo2 info2(vk::Format::eR8G8B8A8Unorm, vk::ImageType::e2D,
        vk::ImageTiling::eLinear, vk::ImageUsageFlagBits::eSampled, {}, &ext);
    vk::ExternalImageFormatProperties ex;
    vk::ImageFormatProperties2 ip({}, &ex);
    image_ok = gpu.getImageFormatProperties2(&info2, &ip) == vk::Result::eSuccess &&
        bool(ex.externalMemoryProperties.externalMemoryFeatures & vk::ExternalMemoryFeatureFlagBits::eImportable);
    if (!buffer_ok && !image_ok) return false;
    extensions.insert(extensions.end(), std::begin(required), std::end(required));
    return true;
}

Buffer import_dma_buf(vk::PhysicalDevice gpu, vk::Device device,
                        const AVDRMObjectDescriptor &object, vk::DeviceSize size) {
    Buffer b;
    struct stat st{};
    if (!size || size > gpu.getProperties().limits.maxStorageBufferRange ||
        fstat(object.fd, &st) || st.st_size <= 0 || uint64_t(st.st_size) < object.size) return {};
    auto fd_properties = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
        device.getProcAddr("vkGetMemoryFdPropertiesKHR"));
    if (!fd_properties) return {};
    VkMemoryFdPropertiesKHR props{};
    props.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
    if (fd_properties(device, VkExternalMemoryHandleTypeFlagBits(dma_handle), object.fd, &props) != VK_SUCCESS)
        return {};
    vk::ExternalMemoryBufferCreateInfo external(dma_handle);
    try {
        b.handle = device.createBufferUnique(vk::BufferCreateInfo({}, size, Usage::eStorageBuffer).setPNext(&external));
        const auto req = device.getBufferMemoryRequirements(*b.handle);
        const uint32_t types = req.memoryTypeBits & props.memoryTypeBits;
        if (!types || req.size > uint64_t(st.st_size)) return {};
        // Use the actual allocation size (often page-rounded by the exporter).
        // Dedicate this import even on devices which merely prefer it.
        vk::MemoryDedicatedAllocateInfo dedicated({}, *b.handle);
        const int fd = fcntl(object.fd, F_DUPFD_CLOEXEC, 0);
        if (fd < 0) return {};
        vk::ImportMemoryFdInfoKHR import(dma_handle, fd, &dedicated);
        try {
            b.memory = device.allocateMemoryUnique(vk::MemoryAllocateInfo(st.st_size, __builtin_ctz(types), &import));
        } catch (...) {
            close(fd); // Vulkan takes ownership only on successful allocation.
            throw;
        }
        device.bindBufferMemory(*b.handle, *b.memory, 0);
    } catch (const vk::DeviceLostError &) {
        throw;
    } catch (const vk::SystemError &) {
        return {}; // Incompatible exporter or allocation: try the mapped upload.
    }
    return b;
}

void wait_for_producer(int fd) {
    pollfd p{fd, POLLIN, 0}; // dma-buf implicit synchronization: wait for exclusive writer.
    int rc;
    do { rc = poll(&p, 1, -1); } while (rc < 0 && errno == EINTR);
    if (rc <= 0 || !(p.revents & POLLIN) || (p.revents & (POLLERR | POLLNVAL | POLLHUP)))
        throw std::runtime_error("Waiting for decoder DMA-BUF failed");
}
#endif

struct PlaneImage {
    vk::UniqueDeviceMemory memory;
    vk::UniqueImage image;
    vk::UniqueImageView view;
    vk::Extent3D extent;
};

// Layout also declared in remap.comp. Every vec4 starts at a 16-byte boundary.
struct FrameParams {
    int input_size[2], surface_size[2];
    float output_size[2], virtual_height, fov;
    float lens[4], distortion[4], field_limit;
    int row_count, bgra, full_range;
    float kr_kb[2];
    int nv12;
};
static_assert(sizeof(FrameParams) == 92 && offsetof(FrameParams, lens) == 32);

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
    vk::UniquePipeline conversion, texture_pipeline;
    std::array<PlaneImage, 2> planes;
    vk::UniqueSampler sampler;
    vk::DeviceSize chroma_offset = 0;
    vk::CommandBuffer plane_cmd;
    vk::UniqueQueryPool timestamps;
    uint32_t timestamp_bits = 0;
    double timestamp_ns = 0;
    vk::UniqueDescriptorPool descriptors;
    vk::DescriptorSet set;
    vk::UniqueCommandPool commands;
    vk::CommandBuffer cmd, warp_cmd;
    vk::UniqueFence fence;
    vk::UniqueSemaphore acquired;
    vk::UniqueSwapchainKHR swapchain;
    std::vector<vk::Image> images;
    // Declared after swapchain so views/pool are destroyed before their images.
    std::vector<vk::UniqueImageView> display_views;
    vk::UniqueDescriptorPool output_pool;
    std::vector<vk::DescriptorSet> output_sets;
    vk::UniqueDescriptorSetLayout output_set_layout;
    vk::UniquePipelineLayout direct_layout;
    vk::UniquePipeline direct_pipeline, direct_texture;
    bool direct = false;
    void init_direct();
    std::vector<vk::UniqueSemaphore> rendered;
    Buffer source, rotations, pixels, sampled_yuv;
    bool dma_capable = false, reported_import = false, reported_fallback = false;
    struct FrameDeleter { void operator()(AVFrame *f) const { av_frame_free(&f); } };
    std::unique_ptr<AVFrame, FrameDeleter> decoder_frame;
    bool buffer_ok = false, image_ok = false;
    PlaneImage atlas;
    vk::UniqueSampler atlas_sampler;
    vk::UniquePipeline atlas_pipeline, direct_atlas;
#ifdef __linux__
    bool import_atlas(const AVDRMObjectDescriptor &object, vk::DeviceSize size);
#endif
    Buffer imported; // Destroy before decoder_frame returns the surface to the decoder.
    uint8_t *source_bytes = nullptr;
    float *row_data = nullptr;
    FrameParams params{};
    std::optional<Clock::time_point> start;
    bool open = true, rebuild = true;

    void init(const Config &c, bool profile);
    void select_device();
    Buffer buffer(vk::DeviceSize size, vk::BufferUsageFlags usage, vk::MemoryPropertyFlags flags);
    void init_planes(int w, int h);
    void copy_planes(vk::CommandBuffer cb);
    bool prepare_swapchain();
    bool events();
    bool draw(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                RemapTiming &timing, StageTimes *times);
    void record(uint32_t index);
    void upload(const AVFrame &frame, StageTimes *times);
    void bind_source();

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

void VulkanDisplay::Impl::init_planes(int w, int h) {
    const std::array<vk::Format, 2> formats{vk::Format::eR8Unorm, vk::Format::eR8G8Unorm};
    const auto usage = vk::ImageUsageFlagBits::eSampled | vk::ImageUsageFlagBits::eTransferDst;
    for (auto f : formats) {
        VkImageFormatProperties caps{};
        if (!(gpu.getFormatProperties(f).optimalTilingFeatures & vk::FormatFeatureFlagBits::eSampledImageFilterLinear) ||
            vkGetPhysicalDeviceImageFormatProperties(gpu, VkFormat(f), VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                VkImageUsageFlags(usage), 0, &caps) != VK_SUCCESS ||
            uint32_t(w) > caps.maxExtent.width || uint32_t(h) > caps.maxExtent.height)
            return; // Keep the storage-buffer sampler on devices without suitable images.
    }
    for (unsigned i = 0; i < planes.size(); ++i) {
        auto &p = planes[i];
        p.extent = vk::Extent3D(i ? (w + 1) / 2 : w, i ? (h + 1) / 2 : h, 1);
        p.image = device->createImageUnique({{}, vk::ImageType::e2D, formats[i], p.extent, 1, 1,
            vk::SampleCountFlagBits::e1, vk::ImageTiling::eOptimal, usage});
        const auto req = device->getImageMemoryRequirements(*p.image);
        const auto mem = gpu.getMemoryProperties();
        uint32_t t = 0;
        while (t < mem.memoryTypeCount && (!(req.memoryTypeBits & (1u << t)) ||
                !(mem.memoryTypes[t].propertyFlags & Memory::eDeviceLocal))) ++t;
        if (t == mem.memoryTypeCount) return;
        p.memory = device->allocateMemoryUnique({req.size, t});
        device->bindImageMemory(*p.image, *p.memory, 0);
        p.view = device->createImageViewUnique({{}, *p.image, vk::ImageViewType::e2D, formats[i], {},
            {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1}});
    }
    const auto edge = vk::SamplerAddressMode::eClampToEdge;
    sampler = device->createSamplerUnique({{}, vk::Filter::eLinear, vk::Filter::eLinear,
        vk::SamplerMipmapMode::eNearest, edge, edge, edge});
}

void VulkanDisplay::Impl::copy_planes(vk::CommandBuffer cb) {
    using Layout = vk::ImageLayout;
    using Stage = vk::PipelineStageFlagBits;
    using Access = vk::AccessFlagBits;
    // The previous frame's fence has completed; discard both old image contents.
    for (unsigned i = 0; i < planes.size(); ++i) {
        auto image = *planes[i].image;
        vk::ImageMemoryBarrier b({}, Access::eTransferWrite, Layout::eUndefined, Layout::eTransferDstOptimal,
            VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, image, {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1});
        cb.pipelineBarrier(Stage::eTopOfPipe, Stage::eTransfer, {}, {}, {}, b);
        vk::BufferImageCopy region(i ? chroma_offset : 0, 0, 0, {vk::ImageAspectFlagBits::eColor, 0, 0, 1}, {}, planes[i].extent);
        cb.copyBufferToImage(*source.handle, image, Layout::eTransferDstOptimal, region);
        b.setOldLayout(Layout::eTransferDstOptimal).setNewLayout(Layout::eShaderReadOnlyOptimal)
            .setSrcAccessMask(Access::eTransferWrite).setDstAccessMask(Access::eShaderRead);
        cb.pipelineBarrier(Stage::eTransfer, Stage::eComputeShader, {}, {}, {}, b);
    }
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
    vk::ApplicationInfo app;
    app.apiVersion = VK_API_VERSION_1_0;
#ifdef __linux__
    auto enumerate_version = reinterpret_cast<PFN_vkEnumerateInstanceVersion>(
        vkGetInstanceProcAddr(nullptr, "vkEnumerateInstanceVersion"));
    uint32_t version = 0;
    if (enumerate_version && enumerate_version(&version) == VK_SUCCESS && version >= VK_API_VERSION_1_1)
        app.apiVersion = VK_API_VERSION_1_1;
#endif
    vk::InstanceCreateInfo instance_info;
    instance_info.pApplicationInfo = &app;
    instance_info.setPEnabledExtensionNames(extensions);
    instance = vk::createInstanceUnique(instance_info);
    VkSurfaceKHR raw;
    if (!SDL_Vulkan_CreateSurface(window.get(), *instance, &raw))
        throw std::runtime_error(std::string("Create Vulkan surface: ") + SDL_GetError());
    surface = vk::UniqueSurfaceKHR(raw, {*instance});
    select_device();

    float priority = 1;
    vk::DeviceQueueCreateInfo queue_info({}, family, 1, &priority);
    std::vector<const char *> device_ext{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
#ifdef __linux__
    dma_capable = app.apiVersion >= VK_API_VERSION_1_1 && enable_dma_buf(gpu, device_ext, buffer_ok, image_ok);
#endif
    device = gpu.createDeviceUnique(vk::DeviceCreateInfo().setQueueCreateInfos(queue_info)
                                        .setPEnabledExtensionNames(device_ext));
    queue = device->getQueue(family, 0);

    auto compute = vk::ShaderStageFlagBits::eCompute;
    auto storage = vk::DescriptorType::eStorageBuffer;
    init_planes(c.input_width, c.input_height);
    std::vector<vk::DescriptorSetLayoutBinding> bindings(4);
    for (uint32_t i = 0; i < bindings.size(); ++i)
        bindings[i] = vk::DescriptorSetLayoutBinding(i, storage, 1, compute);
    if (sampler)
        for (uint32_t i : {4u, 5u}) bindings.emplace_back(i, vk::DescriptorType::eCombinedImageSampler, 1, compute);
    if (image_ok) bindings.emplace_back(6, vk::DescriptorType::eCombinedImageSampler, 1, compute);
    set_layout = device->createDescriptorSetLayoutUnique({{}, bindings});
    vk::PushConstantRange constants(compute, 0, sizeof(params));
    layout = device->createPipelineLayoutUnique({{}, *set_layout, constants});
    auto shader = device->createShaderModuleUnique({{}, sizeof(remap_spv), remap_spv});
    vk::PipelineShaderStageCreateInfo stage({}, compute, *shader, "main");
    timestamp_bits = gpu.getQueueFamilyProperties()[family].timestampValidBits;
    timestamp_ns = gpu.getProperties().limits.timestampPeriod;
    if (profile) {
        if (timestamp_bits)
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
    if (sampler) {
        auto tex = device->createShaderModuleUnique({{}, sizeof(texture_remap_spv), texture_remap_spv});
        int pass = profile ? 1 : 0;
        vk::SpecializationMapEntry entry(0, 0, sizeof(pass));
        vk::SpecializationInfo spec(1, &entry, sizeof(pass), &pass);
        vk::PipelineShaderStageCreateInfo ts({}, compute, *tex, "main", &spec);
        texture_pipeline = device->createComputePipelineUnique({}, {{}, ts, *layout}).value;
    }
    std::vector<vk::DescriptorPoolSize> pool_size{{storage, 4}};
    if (image_ok) {
        atlas_sampler = device->createSamplerUnique(vk::SamplerCreateInfo{});
        auto module = device->createShaderModuleUnique({{}, sizeof(atlas_remap_spv), atlas_remap_spv});
        int pass = profile ? 1 : 0;
        vk::SpecializationMapEntry e(0, 0, sizeof(pass));
        vk::SpecializationInfo spec(1, &e, sizeof(pass), &pass);
        vk::PipelineShaderStageCreateInfo st({}, compute, *module, "main", &spec);
        atlas_pipeline = device->createComputePipelineUnique({}, {{}, st, *layout}).value;
    }
    if (sampler || image_ok) pool_size.emplace_back(vk::DescriptorType::eCombinedImageSampler, (sampler ? 2 : 0) + image_ok);
    descriptors = device->createDescriptorPoolUnique({{}, 1, pool_size});
    set = device->allocateDescriptorSets({*descriptors, *set_layout}).front();
    if (sampler) {
        for (unsigned i = 0; i < planes.size(); ++i) {
            vk::DescriptorImageInfo desc(*sampler, *planes[i].view, vk::ImageLayout::eShaderReadOnlyOptimal);
            vk::WriteDescriptorSet write(set, 4 + i, 0, 1, vk::DescriptorType::eCombinedImageSampler, &desc);
            device->updateDescriptorSets(write, {});
        }
    }
    commands = device->createCommandPoolUnique({vk::CommandPoolCreateFlagBits::eResetCommandBuffer, family});
    cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1}).front();
    if (profile)
        warp_cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1}).front();
    if (profile && sampler)
        plane_cmd = device->allocateCommandBuffers({*commands, vk::CommandBufferLevel::ePrimary, 1}).front();
    fence = device->createFenceUnique({vk::FenceCreateFlagBits::eSignaled});
    acquired = device->createSemaphoreUnique({});

    auto host = Memory::eHostVisible | Memory::eHostCoherent;
    chroma_offset = (size_t(c.input_width) * c.input_height + 3) & ~vk::DeviceSize(3);
    size_t bytes = chroma_offset +
                    2 * size_t((c.input_width + 1) / 2) * ((c.input_height + 1) / 2);
    source = buffer((bytes + 3) / 4 * 4, Usage::eStorageBuffer | Usage::eTransferSrc, host);
    rotations = buffer(c.input_height * 12 * sizeof(float), Usage::eStorageBuffer, host);
    source_bytes = static_cast<uint8_t *>(device->mapMemory(*source.memory, 0, VK_WHOLE_SIZE));
    row_data = static_cast<float *>(device->mapMemory(*rotations.memory, 0, VK_WHOLE_SIZE));

    params = {{c.input_width, c.input_height}, {}, {float(c.output_width), float(c.output_height)},
                float(virtual_height(c)), 1.0f, {float(c.fx), float(c.fy), float(c.cx), float(c.cy)},
                {}, float(c.field_limit), 0, 0, 0, {}, 0};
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

void VulkanDisplay::Impl::init_direct() {
    if (direct_pipeline) return;
    vk::DescriptorSetLayoutBinding out(0, vk::DescriptorType::eStorageImage, 1, vk::ShaderStageFlagBits::eCompute);
    output_set_layout = device->createDescriptorSetLayoutUnique({{}, out});
    std::array<vk::DescriptorSetLayout, 2> sets{*set_layout, *output_set_layout};
    vk::PushConstantRange pc(vk::ShaderStageFlagBits::eCompute, 0, sizeof(params));
    direct_layout = device->createPipelineLayoutUnique({{}, sets, pc});
    int pass = warp_cmd ? 2 : 0; // Profiling keeps its original warp-only submission.
    vk::SpecializationMapEntry entry(0, 0, sizeof(pass));
    vk::SpecializationInfo spec(1, &entry, sizeof(pass), &pass);
    auto make = [&](const auto &code) {
        auto module = device->createShaderModuleUnique({{}, sizeof(code), code});
        vk::PipelineShaderStageCreateInfo stage({}, vk::ShaderStageFlagBits::eCompute, *module, "main", &spec);
        return device->createComputePipelineUnique({}, {{}, stage, *direct_layout}).value;
    };
    if (texture_pipeline && !warp_cmd) direct_texture = make(direct_texture_remap_spv);
    if (atlas_pipeline && !warp_cmd) direct_atlas = make(direct_atlas_remap_spv);
    direct_pipeline = make(direct_remap_spv);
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
    direct = false;
    const char *force_copy = std::getenv("EIS_FORCE_SWAPCHAIN_COPY");
    if ((!force_copy || std::strcmp(force_copy, "1") != 0) &&
        (caps.supportedUsageFlags & vk::ImageUsageFlagBits::eStorage)) {
        const auto rgba = vk::Format::eR8G8B8A8Unorm;
        auto it = std::find_if(formats.begin(), formats.end(), [&](auto f) {
            return f.format == rgba && f.colorSpace == vk::ColorSpaceKHR::eSrgbNonlinear;
        });
        VkImageFormatProperties ip{};
        if (it != formats.end() &&
            (gpu.getFormatProperties(rgba).optimalTilingFeatures & vk::FormatFeatureFlagBits::eStorageImage) &&
            vkGetPhysicalDeviceImageFormatProperties(gpu, VkFormat(rgba), VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                VK_IMAGE_USAGE_STORAGE_BIT, 0, &ip) == VK_SUCCESS && extent.width <= ip.maxExtent.width &&
            extent.height <= ip.maxExtent.height && (ip.sampleCounts & VK_SAMPLE_COUNT_1_BIT)) {
            init_direct();
            format = it;
            direct = true;
        }
    }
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
                                    extent, 1, direct ? vk::ImageUsageFlagBits::eStorage : vk::ImageUsageFlagBits::eTransferDst);
    info.setPreTransform(caps.currentTransform).setCompositeAlpha(alpha).setClipped(true)
        .setPresentMode(vk::PresentModeKHR::eFifo).setOldSwapchain(swapchain.get());
    output_sets.clear();
    output_pool.reset();
    display_views.clear();
    swapchain = device->createSwapchainKHRUnique(info);
    images = device->getSwapchainImagesKHR(*swapchain);
    if (direct) {
        uint32_t n = static_cast<uint32_t>(images.size());
        vk::DescriptorPoolSize pool_size(vk::DescriptorType::eStorageImage, n);
        output_pool = device->createDescriptorPoolUnique({{}, n, pool_size});
        std::vector<vk::DescriptorSetLayout> layouts(n, *output_set_layout);
        output_sets = device->allocateDescriptorSets({*output_pool, layouts});
        for (uint32_t i = 0; i < n; ++i) {
            display_views.push_back(device->createImageViewUnique({{}, images[i], vk::ImageViewType::e2D,
                format->format, {}, {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1}}));
            vk::DescriptorImageInfo desc({}, *display_views.back(), vk::ImageLayout::eGeneral);
            device->updateDescriptorSets(vk::WriteDescriptorSet(output_sets[i], 0, 0, 1,
                vk::DescriptorType::eStorageImage, &desc), {});
        }
    }
    std::cerr << "Vulkan swapchain: " << (direct ? "direct storage" : "buffer copy") << " ("
                << vk::to_string(format->format) << ")\n";
    rendered.clear();
    for (size_t i = 0; i < images.size(); ++i)
        rendered.push_back(device->createSemaphoreUnique({}));

    pixels.handle.reset();
    // Keep unused buffer bindings valid without allocating a frame-sized output.
    pixels = buffer(direct ? 16 : size_t(extent.width) * extent.height * 4, Usage::eStorageBuffer | Usage::eTransferSrc,
                    Memory::eDeviceLocal);
    if (warp_cmd) {
        sampled_yuv.handle.reset();
        sampled_yuv = buffer(size_t(extent.width) * extent.height * 4 * sizeof(float),
                            Usage::eStorageBuffer, Memory::eDeviceLocal);
    }
    std::array<vk::Buffer, 4> buffers{*source.handle, *rotations.handle, *pixels.handle,
                                        warp_cmd ? *sampled_yuv.handle : *pixels.handle};
    for (uint32_t i = 1; i < buffers.size(); ++i) {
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

#ifdef __linux__
bool VulkanDisplay::Impl::import_atlas(const AVDRMObjectDescriptor &obj, vk::DeviceSize size) {
    // storage-buffer imports aren't supported by all PowerVR drivers. For packed
    // YU12, a linear RGBA8 image with an exact row pitch is a byte-addressable atlas.
    const uint32_t height = uint32_t((size + 4095) / 4096);
    if (height > gpu.getProperties().limits.maxImageDimension2D) return false;
    struct stat st{};
    if (fstat(obj.fd, &st) || st.st_size <= 0) return false;
    auto get_props = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(device->getProcAddr("vkGetMemoryFdPropertiesKHR"));
    vk::MemoryFdPropertiesKHR props;
    if (!get_props || get_props(*device, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT, obj.fd,
        reinterpret_cast<VkMemoryFdPropertiesKHR *>(&props)) != VK_SUCCESS) return false;
    PlaneImage im;
    try {
        vk::ExternalMemoryImageCreateInfo external(dma_handle);
        vk::ImageCreateInfo ci({}, vk::ImageType::e2D, vk::Format::eR8G8B8A8Unorm, {1024, height, 1}, 1, 1,
            vk::SampleCountFlagBits::e1, vk::ImageTiling::eLinear, vk::ImageUsageFlagBits::eSampled);
        ci.setPNext(&external).setInitialLayout(vk::ImageLayout::ePreinitialized);
        im.image = device->createImageUnique(ci);
        const auto l = device->getImageSubresourceLayout(*im.image, {vk::ImageAspectFlagBits::eColor, 0, 0});
        const auto req = device->getImageMemoryRequirements(*im.image);
        const uint32_t bits = req.memoryTypeBits & props.memoryTypeBits;
        if (!bits || l.rowPitch != 4096 || l.offset != 0 || req.size > uint64_t(st.st_size)) return false;
        const int fd = fcntl(obj.fd, F_DUPFD_CLOEXEC, 0);
        if (fd < 0) return false;
        vk::MemoryDedicatedAllocateInfo dedicated(*im.image, {});
        vk::ImportMemoryFdInfoKHR ext(dma_handle, fd, &dedicated);
        try { im.memory = device->allocateMemoryUnique({uint64_t(st.st_size), uint32_t(__builtin_ctz(bits)), &ext}); }
        catch (...) { close(fd); throw; }
        device->bindImageMemory(*im.image, *im.memory, 0);
        im.view = device->createImageViewUnique({{}, *im.image, vk::ImageViewType::e2D, ci.format, {},
            {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1}});
    } catch (const vk::DeviceLostError &) { throw; }
        catch (const vk::SystemError &) { return false; }
    atlas = std::move(im);
    vk::DescriptorImageInfo desc(*atlas_sampler, *atlas.view, vk::ImageLayout::eShaderReadOnlyOptimal);
    device->updateDescriptorSets(vk::WriteDescriptorSet(set, 6, 0, 1, vk::DescriptorType::eCombinedImageSampler, &desc), {});
    return true;
}
#endif

void VulkanDisplay::Impl::bind_source() {
    vk::DescriptorBufferInfo desc(imported.handle ? *imported.handle : *source.handle, 0, VK_WHOLE_SIZE);
    vk::WriteDescriptorSet write(set, 0, 0, 1, vk::DescriptorType::eStorageBuffer, nullptr, &desc);
    device->updateDescriptorSets(write, {});
}

void VulkanDisplay::Impl::record(uint32_t index) {
    using Stage = vk::PipelineStageFlagBits;
    using Access = vk::AccessFlagBits;
    using Layout = vk::ImageLayout;
    auto begin = [&](vk::CommandBuffer cb, vk::Pipeline active) {
        cb.reset();
        cb.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        auto active_layout = *layout;
        if (direct && cb == cmd) {
            active_layout = *direct_layout;
            if (atlas_pipeline && active == *atlas_pipeline) active = *direct_atlas;
            else active = texture_pipeline && active == *texture_pipeline ? *direct_texture : *direct_pipeline;
            cb.bindDescriptorSets(vk::PipelineBindPoint::eCompute, active_layout, 1, output_sets[index], {});
        }
        cb.bindPipeline(vk::PipelineBindPoint::eCompute, active);
        cb.bindDescriptorSets(vk::PipelineBindPoint::eCompute, active_layout, 0, set, {});
        cb.pushConstants(active_layout, vk::ShaderStageFlagBits::eCompute, 0, sizeof(params), &params);
    };
    auto ownership = [&](vk::CommandBuffer cb, bool acquire) {
        if (atlas.view) {
            vk::ImageMemoryBarrier b({}, {}, acquire ? Layout::ePreinitialized : Layout::eShaderReadOnlyOptimal,
                acquire ? Layout::eShaderReadOnlyOptimal : Layout::eGeneral,
                acquire ? VK_QUEUE_FAMILY_FOREIGN_EXT : family, acquire ? family : VK_QUEUE_FAMILY_FOREIGN_EXT,
                *atlas.image, {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1});
            if (acquire) b.setDstAccessMask(Access::eShaderRead); else b.setSrcAccessMask(Access::eShaderRead);
            cb.pipelineBarrier(acquire ? Stage::eTopOfPipe : Stage::eComputeShader,
                                acquire ? Stage::eComputeShader : Stage::eBottomOfPipe, {}, {}, {}, b);
            return;
        }
        if (!imported.handle) return;
        const vk::AccessFlags read = Access::eShaderRead;
        vk::BufferMemoryBarrier b(acquire ? vk::AccessFlags{} : read, acquire ? read : vk::AccessFlags{},
            acquire ? VK_QUEUE_FAMILY_FOREIGN_EXT : family, acquire ? family : VK_QUEUE_FAMILY_FOREIGN_EXT,
            *imported.handle, 0, VK_WHOLE_SIZE);
        cb.pipelineBarrier(acquire ? Stage::eTopOfPipe : Stage::eComputeShader,
                            acquire ? Stage::eComputeShader : Stage::eBottomOfPipe, {}, {}, b, {});
    };
    const uint32_t groups_x = (params.surface_size[0] + 15) / 16;
    const uint32_t groups_y = (params.surface_size[1] + 15) / 16;
    if (warp_cmd) {
        if (params.nv12 && sampler) {
            plane_cmd.reset();
            plane_cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
            copy_planes(plane_cmd);
            plane_cmd.end();
        }
        begin(warp_cmd, atlas.view ? *atlas_pipeline : (params.nv12 && sampler ? *texture_pipeline : *pipeline));
        ownership(warp_cmd, true);
        if (timestamps) {
            warp_cmd.resetQueryPool(*timestamps, 0, 2);
            warp_cmd.writeTimestamp(Stage::eTopOfPipe, *timestamps, 0);
        }
        warp_cmd.dispatch(groups_x, groups_y, 1);
        if (timestamps)
            warp_cmd.writeTimestamp(Stage::eBottomOfPipe, *timestamps, 1);
        ownership(warp_cmd, false);
        warp_cmd.end();
        begin(cmd, *conversion);
        vk::MemoryBarrier sampled(Access::eShaderWrite, Access::eShaderRead);
        cmd.pipelineBarrier(Stage::eComputeShader, Stage::eComputeShader, {}, sampled, {}, {});
    } else {
        begin(cmd, atlas.view ? *atlas_pipeline : (params.nv12 && sampler ? *texture_pipeline : *pipeline));
        ownership(cmd, true);
        if (params.nv12 && sampler) copy_planes(cmd);
    }
    if (direct) {
        vk::ImageMemoryBarrier image({}, Access::eShaderWrite, Layout::eUndefined, Layout::eGeneral,
            VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, images[index], {vk::ImageAspectFlagBits::eColor, 0, 1, 0, 1});
        // Full overwrite: discard old pixels, but chain the transition to the acquire wait.
        cmd.pipelineBarrier(Stage::eComputeShader, Stage::eComputeShader, {}, {}, {}, image);
        cmd.dispatch(groups_x, groups_y, 1);
        if (!warp_cmd) ownership(cmd, false);
        image.setOldLayout(Layout::eGeneral).setNewLayout(Layout::ePresentSrcKHR)
            .setSrcAccessMask(Access::eShaderWrite).setDstAccessMask({});
        cmd.pipelineBarrier(Stage::eComputeShader, Stage::eBottomOfPipe, {}, {}, {}, image);
        cmd.end();
        return;
    }
    cmd.dispatch(groups_x, groups_y, 1);
    if (!warp_cmd) ownership(cmd, false);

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

void VulkanDisplay::Impl::upload(const AVFrame &frame, StageTimes *times) {
    if (frame.format != AV_PIX_FMT_NV12 && frame.format != AV_PIX_FMT_YUV420P && frame.format != AV_PIX_FMT_YUVJ420P)
        throw std::runtime_error("Unsupported mapped Vulkan input format");
    params.nv12 = frame.format == AV_PIX_FMT_NV12;
    uint8_t *dst = source_bytes;
    auto copy_plane = [&](int plane, int width_bytes, int height) {
        const int stride = frame.linesize[plane];
        if (!frame.data[plane] || std::abs(int64_t(stride)) < width_bytes)
            throw std::runtime_error("Invalid Vulkan input plane or pitch");
        if (stride == width_bytes) {
            std::memcpy(dst, frame.data[plane], size_t(width_bytes) * height);
            dst += size_t(width_bytes) * height;
        } else {
            for (int y = 0; y < height; ++y, dst += width_bytes)
                std::memcpy(dst, frame.data[plane] + ptrdiff_t(y) * stride, width_bytes);
        }
    };
    {
        StageTimer timer(times, Stage::UploadY);
        copy_plane(0, frame.width, frame.height);
    }
    {
        StageTimer timer(times, Stage::UploadUV);
        const int cw = (frame.width + 1) / 2, ch = (frame.height + 1) / 2;
        if (params.nv12) {
            if (sampler) dst = source_bytes + chroma_offset;
            copy_plane(1, 2 * cw, ch);
        } else {
            copy_plane(1, cw, ch);
            copy_plane(2, cw, ch);
        }
    }
}

bool VulkanDisplay::Impl::draw(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                                RemapTiming &timing, StageTimes *times) {
    timing = {};
    if (frame.width != params.input_size[0] || frame.height != params.input_size[1] ||
        rows.empty() || rows.size() > size_t(frame.height))
        throw std::runtime_error("Unsupported Vulkan input frame or row matrices");
    if (timed(times, Stage::PreviousFence, [&] { return device->waitForFences(*fence, true, UINT64_MAX); })
        != vk::Result::eSuccess)
        throw std::runtime_error("Vulkan frame fence timed out");

    // The previous submission (including its foreign-ownership release) is done.
    atlas.view.reset();
    atlas.image.reset();
    atlas.memory.reset();
    imported.handle.reset();
    imported.memory.reset();
    decoder_frame.reset();
#ifdef __linux__
    if (frame.format == AV_PIX_FMT_DRM_PRIME) {
        const auto *d = reinterpret_cast<const AVDRMFrameDescriptor *>(frame.data[0]);
        if (!d) throw std::runtime_error("Missing DRM frame descriptor");
        if (d->nb_objects < 1 || d->nb_objects > AV_DRM_MAX_PLANES)
            throw std::runtime_error("Invalid DRM object count");
        for (int i = 0; i < d->nb_objects; ++i) {
            const auto &object = d->objects[i];
            struct stat st{};
            if (object.fd < 0 || fstat(object.fd, &st) || st.st_size <= 0 ||
                !object.size || object.size > uint64_t(st.st_size))
                throw std::runtime_error("Invalid DRM object size or fd");
            wait_for_producer(object.fd); // Also required before CPU-mapped fallback.
        }
        const auto size = packed_yu12_size(*d, frame.width, frame.height);
        if (image_ok && size && frame.buf[0]) import_atlas(d->objects[0], size);
        if (!atlas.view && buffer_ok && size && frame.buf[0])
            imported = import_dma_buf(gpu, *device, d->objects[0], size);
        if (atlas.view || imported.handle) {
            // An imported fd keeps the allocation alive, not the decoder pool slot.
            decoder_frame.reset(av_frame_clone(&frame));
            if (!decoder_frame) throw std::bad_alloc();
            params.nv12 = 0;
            if (!reported_import) {
                std::cerr << "Vulkan input: DMA-BUF zero-copy (packed YU12, " << (atlas.view ? "linear image" : "storage buffer") << ")\n";
                reported_import = true;
            }
        } else {
            if (!reported_fallback) {
                std::cerr << "Vulkan input: DMA-BUF import unavailable for frame; using mapped upload\n";
                reported_fallback = true;
            }
            MappedDrmFrame mapped(frame);
            upload(mapped.view(), times);
        }
    } else
#endif
        upload(frame, times);
    bind_source();
    {
        StageTimer timer(times, Stage::UploadRows);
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
            StageTimer timer(times, Stage::Pace);
            std::this_thread::sleep_until(std::min(due, Clock::now() + std::chrono::milliseconds(5)));
            continue;
        }

        // 获得可写图像
        uint32_t index;
        auto result = timed(times, Stage::Acquire, [&] {
            return device->acquireNextImageKHR(*swapchain, 20000000, *acquired, {}, &index);
        });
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
        if (plane_cmd && params.nv12) {
            StageTimer timer(times, Stage::TextureTransfer);
            vk::SubmitInfo transfer;
            transfer.setCommandBuffers(plane_cmd);
            device->resetFences(*fence);
            queue.submit(transfer, *fence);
            if (device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess)
                throw std::runtime_error("Vulkan texture upload timed out");
        }
        if (warp_cmd) {
            // Nothing in this submission touches the swapchain image. Do not wait
            // on acquire, or include conversion/copy/present in the measurement.
            vk::SubmitInfo warp_submit;
            warp_submit.setCommandBuffers(warp_cmd);
            device->resetFences(*fence);
            const auto start = Clock::now();
            queue.submit(warp_submit, *fence);
            if (device->waitForFences(*fence, true, UINT64_MAX) != vk::Result::eSuccess)
                throw std::runtime_error("Vulkan warp fence timed out");
            timing.fence_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            if (times)
                (*times)[Stage::GpuFence] += timing.fence_ms; // Include retries after swapchain changes.
            if (timestamps) {
                uint64_t ticks[2];
                if (device->getQueryPoolResults(*timestamps, 0, 2, sizeof(ticks), ticks, sizeof(uint64_t),
                                                vk::QueryResultFlagBits::e64) == vk::Result::eSuccess) {
                    const uint64_t mask = UINT64_MAX >> (64 - timestamp_bits);
                    const double ms = double((ticks[1] - ticks[0]) & mask) * timestamp_ns / 1e6;
                    if (ms > 0 && ms <= timing.fence_ms)
                        timing.device_ms = ms;
                }
            }
        }
        StageTimer present_timer(times, Stage::Present);
        vk::PipelineStageFlags wait_stage = direct ? vk::PipelineStageFlagBits::eComputeShader : vk::PipelineStageFlagBits::eTransfer;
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
        return true;
    }
    return false;
}

VulkanDisplay::VulkanDisplay(const Config &config, bool profile) : impl(std::make_unique<Impl>()) {
    impl->init(config, profile);
}

VulkanDisplay::~VulkanDisplay() = default;

bool VulkanDisplay::supports_dma_buf() const { return impl->dma_capable; }

bool VulkanDisplay::is_open() { return impl->events(); }

bool VulkanDisplay::present(const AVFrame &frame, const std::vector<Eigen::Matrix3d> &rows, double fov, double pts_ms,
                            RemapTiming &timing, StageTimes *times) {
    return impl->draw(frame, rows, fov, pts_ms, timing, times);
}

} // namespace eis
