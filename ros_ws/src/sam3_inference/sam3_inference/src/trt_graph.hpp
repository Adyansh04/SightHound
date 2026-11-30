#pragma once

// TensorRT engines of the three graphs: built from ONNX when missing or out of date, loaded, and
// their tensors checked and bound.

#include <NvInfer.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "cuda_memory.hpp"
#include "sam3_inference/sam3_engine.hpp"
#include "sam3_inference/tensor_types.hpp"

namespace sam3_inference
{

class Logger : public nvinfer1::ILogger
{
public:
    void log(Severity severity, const char* message) noexcept override
    {
        if (severity <= Severity::kWARNING)
        {
            std::cerr << std::format("[TensorRT] {}\n", message);
        }
    }
};

// TensorRT's factories return null on failure, for a missing GPU too.
template <typename T>
T* nonNull(T* created, std::string_view call)
{
    if (created == nullptr)
    {
        throw std::runtime_error(
            std::format("{} failed: no usable GPU, or a driver too old for this CUDA?", call));
    }
    return created;
}

// The element type of a TensorRT data type; throws for one the engine does not handle.
ElementType elementType(nvinfer1::DataType type, const std::string& tensor);

// One engine with its context and the buffers it owns, by tensor name.
struct Graph
{
    std::string                                  name;
    std::unique_ptr<nvinfer1::ICudaEngine>       engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    std::map<std::string, DeviceBuffer>          owned;

    [[nodiscard]] bool has(const std::string& tensor) const
    {
        const std::vector<std::string> all = names();
        return std::ranges::find(all, tensor) != all.end();
    }

    [[nodiscard]] std::size_t count(const std::string& tensor) const
    {
        const nvinfer1::Dims dims = engine->getTensorShape(tensor.c_str());
        std::size_t          n    = 1;
        for (int i = 0; i < dims.nbDims; ++i)
        {
            n *= static_cast<std::size_t>(std::max<std::int64_t>(dims.d[i], 1));
        }
        return n;
    }

    [[nodiscard]] ElementType type(const std::string& tensor) const
    {
        return elementType(engine->getTensorDataType(tensor.c_str()), tensor);
    }

    [[nodiscard]] std::size_t bytes(const std::string& tensor) const
    {
        return count(tensor) * elementSize(type(tensor));
    }

    [[nodiscard]] std::vector<std::string> names() const
    {
        std::vector<std::string> out;
        out.reserve(static_cast<std::size_t>(engine->getNbIOTensors()));
        for (int i = 0; i < engine->getNbIOTensors(); ++i)
        {
            out.emplace_back(engine->getIOTensorName(i));
        }
        return out;
    }

    // Allocates the tensors not listed in `shared` and binds them.
    void allocate(const std::vector<std::string>& shared)
    {
        for (const std::string& tensor : names())
        {
            if (std::ranges::find(shared, tensor) != shared.end())
            {
                continue;
            }
            DeviceBuffer buffer(bytes(tensor), name + "/" + tensor);
            bind(tensor, buffer.get());
            owned.emplace(tensor, std::move(buffer));
        }
    }

    void bind(const std::string& tensor, void* address) const
    {
        if (!context->setTensorAddress(tensor.c_str(), address))
        {
            throw std::runtime_error(std::format("Cannot bind tensor {}/{}", name, tensor));
        }
    }

    [[nodiscard]] void* at(const std::string& tensor) const
    {
        const auto it = owned.find(tensor);
        if (it == owned.end())
        {
            throw std::runtime_error(std::format("No buffer for tensor {}/{}", name, tensor));
        }
        return it->second.get();
    }

    void run(cudaStream_t stream) const
    {
        if (!context->enqueueV3(stream))
        {
            throw std::runtime_error(std::format("TensorRT enqueue of {} failed", name));
        }
    }
};

// Loads a graph's engine, building it from its ONNX file first when it is missing or out of date.
Graph loadGraph(
    nvinfer1::IRuntime& runtime, Logger& logger, const EngineConfig& config,
    const std::string& name);

void expectTensor(const Graph& graph, const std::string& tensor, ElementType type, std::size_t count);

// A tensor one graph writes and the next reads must agree in type and size.
void expectSame(const Graph& producer, const Graph& consumer, const std::string& tensor);

}  // namespace sam3_inference
