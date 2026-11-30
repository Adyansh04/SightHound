#pragma once

// CUDA memory and stream owners of the engine; each throws CudaFailure when a call fails.

#include <cuda_runtime_api.h>
#include <driver_types.h>

#include <cstddef>
#include <filesystem>
#include <format>
#include <iostream>
#include <source_location>
#include <string_view>
#include <utility>

#include "sam3_inference/sam3_engine.hpp"

namespace sam3_inference
{

// Throws for a failed CUDA call, naming the call and where it was made.
inline void check(
    cudaError_t status, std::string_view what,
    std::source_location where = std::source_location::current())
{
    if (status != cudaSuccess)
    {
        throw CudaFailure(
            std::format(
                "{} ({}:{}): {}",
                what,
                std::filesystem::path(where.file_name()).filename().string(),
                where.line(),
                cudaGetErrorString(status)),
            status == cudaErrorMemoryAllocation);
    }
}

class DeviceBuffer
{
public:
    DeviceBuffer() = default;
    DeviceBuffer(std::size_t bytes, std::string_view label)
      : bytes_(bytes)
    {
        check(cudaMalloc(&ptr_, bytes), std::format("cudaMalloc of {} ({} bytes)", label, bytes));
    }
    DeviceBuffer(DeviceBuffer&& other) noexcept
      : ptr_(std::exchange(other.ptr_, nullptr))
      , bytes_(std::exchange(other.bytes_, 0))
    {}
    DeviceBuffer& operator=(DeviceBuffer&& other) noexcept
    {
        std::swap(ptr_, other.ptr_);
        std::swap(bytes_, other.bytes_);
        return *this;
    }
    DeviceBuffer(const DeviceBuffer&)            = delete;
    DeviceBuffer& operator=(const DeviceBuffer&) = delete;
    ~DeviceBuffer()
    {
        if (ptr_ != nullptr && cudaFree(ptr_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaFree failed\n";
        }
    }
    [[nodiscard]] void*       get() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    void*       ptr_{ nullptr };
    std::size_t bytes_{ 0 };
};

// Page-locked host memory, so copies to and from the GPU run asynchronously.
class PinnedBuffer
{
public:
    PinnedBuffer() = default;
    PinnedBuffer(std::size_t bytes, std::string_view label)
      : bytes_(bytes)
    {
        check(
            cudaMallocHost(&ptr_, bytes),
            std::format("cudaMallocHost of {} ({} bytes)", label, bytes));
    }
    PinnedBuffer(PinnedBuffer&& other) noexcept
      : ptr_(std::exchange(other.ptr_, nullptr))
      , bytes_(std::exchange(other.bytes_, 0))
    {}
    PinnedBuffer& operator=(PinnedBuffer&& other) noexcept
    {
        std::swap(ptr_, other.ptr_);
        std::swap(bytes_, other.bytes_);
        return *this;
    }
    PinnedBuffer(const PinnedBuffer&)            = delete;
    PinnedBuffer& operator=(const PinnedBuffer&) = delete;
    ~PinnedBuffer()
    {
        if (ptr_ != nullptr && cudaFreeHost(ptr_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaFreeHost failed\n";
        }
    }
    [[nodiscard]] void*       get() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t bytes() const noexcept { return bytes_; }

private:
    void*       ptr_{ nullptr };
    std::size_t bytes_{ 0 };
};

class CudaStream
{
public:
    CudaStream() { check(cudaStreamCreate(&stream_), "cudaStreamCreate"); }
    CudaStream(const CudaStream&)            = delete;
    CudaStream& operator=(const CudaStream&) = delete;
    CudaStream(CudaStream&&)                 = delete;
    CudaStream& operator=(CudaStream&&)      = delete;
    ~CudaStream()
    {
        if (stream_ != nullptr && cudaStreamDestroy(stream_) != cudaSuccess)
        {
            std::cerr << "[sam3] cudaStreamDestroy failed\n";
        }
    }
    [[nodiscard]] cudaStream_t get() const noexcept { return stream_; }

private:
    cudaStream_t stream_{ nullptr };
};

}  // namespace sam3_inference
