#include "trt_graph.hpp"

#include <NvInfer.h>
#include <NvOnnxParser.h>

#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <ios>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace sam3_inference
{
namespace
{

std::vector<char> readFile(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in)
    {
        throw std::runtime_error(std::format("Cannot open {}", path.string()));
    }
    std::vector<char> data(static_cast<std::size_t>(in.tellg()));
    in.seekg(0);
    in.read(data.data(), static_cast<std::streamsize>(data.size()));
    return data;
}

// What an engine is built from: its graph's size and time and the TensorRT version.
std::string sourceStamp(const std::filesystem::path& onnx)
{
    return std::format(
        "{} bytes, written {}, TensorRT {}",
        std::filesystem::file_size(onnx),
        std::filesystem::last_write_time(onnx).time_since_epoch().count(),
        getInferLibVersion());
}

std::filesystem::path sourcePath(const std::filesystem::path& engine_path)
{
    return engine_path.string() + ".source";
}

std::string readSource(const std::filesystem::path& engine_path)
{
    std::ifstream in(sourcePath(engine_path));
    std::string   stamp;
    std::getline(in, stamp);
    return stamp;
}

void buildEngine(
    Logger& logger, const EngineConfig& config, const std::filesystem::path& onnx,
    const std::filesystem::path& engine_path)
{
    std::cerr << std::format(
        "[sam3] building {} from {} (minutes, once per GPU)\n",
        engine_path.filename().string(),
        onnx.string());
    const std::unique_ptr<nvinfer1::IBuilder> builder(
        nonNull(nvinfer1::createInferBuilder(logger), "createInferBuilder"));
#if NV_TENSORRT_MAJOR < 11
    // TensorRT 10 (JetPack 6) builds a weakly typed network unless told, and would recast the
    // graphs' bf16 layers as it saw fit; 11 keeps the types the graph has.
    constexpr std::uint32_t kNetworkFlags =
        1U << static_cast<std::uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kSTRONGLY_TYPED);
#else
    constexpr std::uint32_t kNetworkFlags = 0;
#endif
    const std::unique_ptr<nvinfer1::INetworkDefinition> network(
        nonNull(builder->createNetworkV2(kNetworkFlags), "createNetworkV2"));
    const std::unique_ptr<nvonnxparser::IParser> parser(
        nonNull(nvonnxparser::createParser(*network, logger), "createParser"));
    if (!parser->parseFromFile(onnx.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
    {
        std::string errors;
        for (int i = 0; i < parser->getNbErrors(); ++i)
        {
            errors += std::format("\n  {}", parser->getError(i)->desc());
        }
        throw std::runtime_error(std::format("Cannot parse {}{}", onnx.string(), errors));
    }
    const std::unique_ptr<nvinfer1::IBuilderConfig> build_config(
        nonNull(builder->createBuilderConfig(), "createBuilderConfig"));
    build_config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, config.workspace_bytes);
    const std::unique_ptr<nvinfer1::IHostMemory> serialized(
        builder->buildSerializedNetwork(*network, *build_config));
    if (!serialized)
    {
        throw std::runtime_error(std::format("TensorRT could not build {}", onnx.string()));
    }
    std::filesystem::create_directories(engine_path.parent_path());
    // Written beside its final name and renamed: an interrupted write never looks built.
    const std::filesystem::path partial = engine_path.string() + ".tmp";
    {
        std::ofstream out(partial, std::ios::binary);
        out.write(
            static_cast<const char*>(serialized->data()),
            static_cast<std::streamsize>(serialized->size()));
        out.close();
        if (!out)
        {
            std::error_code ignored;
            std::filesystem::remove(partial, ignored);
            throw std::runtime_error(std::format("Cannot write {}", engine_path.string()));
        }
    }
    std::filesystem::rename(partial, engine_path);
    // Without it the next start builds again, which is slow but correct.
    std::ofstream(sourcePath(engine_path)) << sourceStamp(onnx) << '\n';
}

std::unique_ptr<nvinfer1::ICudaEngine>
deserialize(nvinfer1::IRuntime& runtime, const std::filesystem::path& engine_path)
{
    const std::vector<char> data = readFile(engine_path);
    return std::unique_ptr<nvinfer1::ICudaEngine>(
        runtime.deserializeCudaEngine(data.data(), data.size()));
}

}  // namespace

ElementType elementType(nvinfer1::DataType type, const std::string& tensor)
{
    switch (type)
    {
        case nvinfer1::DataType::kFLOAT:
            return ElementType::kFloat32;
        case nvinfer1::DataType::kBF16:
            return ElementType::kBfloat16;
        case nvinfer1::DataType::kINT32:
            return ElementType::kInt32;
        case nvinfer1::DataType::kINT64:
            return ElementType::kInt64;
        case nvinfer1::DataType::kINT8:
            return ElementType::kInt8;
        case nvinfer1::DataType::kUINT8:
            return ElementType::kUint8;
        case nvinfer1::DataType::kBOOL:
            return ElementType::kBool;
        default:
            throw std::runtime_error(std::format(
                "Tensor {} has the unsupported TensorRT type {}",
                tensor,
                static_cast<int>(type)));
    }
}

Graph loadGraph(
    nvinfer1::IRuntime& runtime, Logger& logger, const EngineConfig& config, const std::string& name)
{
    const std::filesystem::path engine_path =
        config.engine_dir / (name + config.suffix + ".engine");
    const std::filesystem::path onnx = config.model_dir / (name + config.suffix + ".onnx");
    std::error_code             ignored;
    std::filesystem::remove(engine_path.string() + ".tmp", ignored);  // an interrupted build
    const bool have_onnx   = std::filesystem::exists(onnx);
    const bool have_engine = std::filesystem::exists(engine_path);
    if (!have_engine && !have_onnx)
    {
        throw std::runtime_error(
            std::format("Neither {} nor {} exists", engine_path.string(), onnx.string()));
    }
    bool built = false;
    if (have_onnx)
    {
        const std::string recorded = have_engine ? readSource(engine_path) : std::string{};
        // An engine from before the record was kept is adopted unless its graph is newer.
        const bool adopt =
            have_engine && recorded.empty() &&
            std::filesystem::last_write_time(onnx) <= std::filesystem::last_write_time(engine_path);
        if (adopt)
        {
            std::ofstream(sourcePath(engine_path)) << sourceStamp(onnx) << '\n';
        }
        else if (!have_engine || recorded != sourceStamp(onnx))
        {
            buildEngine(logger, config, onnx, engine_path);
            built = true;
        }
    }
    Graph graph;
    graph.name   = name;
    graph.engine = deserialize(runtime, engine_path);
    if (!graph.engine && have_onnx && !built)
    {
        // Built for another GPU or TensorRT: the graph is here, so build it for this one.
        buildEngine(logger, config, onnx, engine_path);
        graph.engine = deserialize(runtime, engine_path);
    }
    if (!graph.engine)
    {
        throw std::runtime_error(std::format(
            "Cannot load {}: built for another GPU or TensorRT? Delete it to rebuild from ONNX",
            engine_path.string()));
    }
    // The three graphs run one after another, so they share one block of activation memory.
    graph.context.reset(graph.engine->createExecutionContext(
        nvinfer1::ExecutionContextAllocationStrategy::kUSER_MANAGED));
    if (!graph.context)
    {
        throw std::runtime_error(
            std::format("No execution context for {} (GPU memory?)", engine_path.string()));
    }
    return graph;
}

void expectTensor(const Graph& graph, const std::string& tensor, ElementType type, std::size_t count)
{
    if (!graph.has(tensor) || graph.type(tensor) != type || graph.count(tensor) != count)
    {
        throw std::runtime_error(std::format(
            "{}/{} is not the tensor the engine expects ({} elements of the exported type): "
            "export all three graphs again in one run",
            graph.name,
            tensor,
            count));
    }
}

// A tensor one graph writes and the next reads must agree in type and size.
void expectSame(const Graph& producer, const Graph& consumer, const std::string& tensor)
{
    if (!producer.has(tensor) || !consumer.has(tensor) ||
        producer.type(tensor) != consumer.type(tensor) ||
        producer.count(tensor) != consumer.count(tensor))
    {
        throw std::runtime_error(std::format(
            "{} differs between {} and {}: export all three graphs again in one run",
            tensor,
            producer.name,
            consumer.name));
    }
}

}  // namespace sam3_inference
