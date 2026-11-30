#include "sam3_inference/sam3_engine.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <driver_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <iostream>
#include <map>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cuda_memory.hpp"
#include "sam3_inference/clip_tokenizer.hpp"
#include "sam3_inference/image_preprocess.hpp"
#include "sam3_inference/mask_postprocess.hpp"
#include "sam3_inference/tensor_types.hpp"
#include "trt_graph.hpp"

namespace sam3_inference
{
namespace
{

constexpr std::size_t kContextLength = 32;

using Clock = std::chrono::steady_clock;

double millisecondsSince(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

}  // namespace

struct Sam3Engine::Impl
{
    struct Prompt
    {
        DeviceBuffer mask;
        DeviceBuffer features;
        // Only when the decoder reads the embeddings too.
        DeviceBuffer embeds;
    };

    Logger                              logger;
    std::size_t                         max_cached_prompts{ 64 };
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    Graph                               image;
    Graph                               text;
    Graph                               decoder;
    ClipTokenizer                       tokenizer;
    CudaStream                          stream;
    DeviceBuffer                        activation;
    PinnedBuffer                        host_image;
    PinnedBuffer                        host_masks;
    // The text encoder's embeddings when the decoder does not read them: every output needs an
    // address.
    DeviceBuffer                  scratch_embeds;
    bool                          decoder_reads_embeds{ false };
    std::map<std::string, Prompt> prompts;
    std::vector<unsigned char>    host_scores;
    std::vector<float>            scores;
    std::size_t                   queries{ 0 };
    int                           mask_size_px{ 0 };
    std::size_t                   mask_bytes{ 0 };
    // Reused between calls: the image at the model's size, as uint8 and as float.
    cv::Mat resized;
    cv::Mat normalised;
    Timing  timing;

    explicit Impl(const EngineConfig& config)
      : max_cached_prompts(std::max<std::size_t>(1, config.max_cached_prompts))
      , tokenizer(config.vocabulary_path)
    {
        int devices = 0;
        check(cudaGetDeviceCount(&devices), "cudaGetDeviceCount");
        if (devices == 0)
        {
            throw std::runtime_error("No CUDA device");
        }
        runtime.reset(nonNull(nvinfer1::createInferRuntime(logger), "createInferRuntime"));
        image   = loadGraph(*runtime, logger, config, "sam3_image_encoder");
        text    = loadGraph(*runtime, logger, config, "sam3_text_encoder");
        decoder = loadGraph(*runtime, logger, config, "sam3_decoder");
        checkTensors();
        shareActivationMemory();

        image.allocate({});
        // The decoder reads the image encoder's outputs and a prompt's cached text features.
        const std::vector<std::string> from_image{ "fpn0", "fpn1", "fpn2", "pos2" };
        std::vector<std::string>       from_text{ "language_mask", "language_features" };
        decoder_reads_embeds = decoder.has("language_embeds");
        if (decoder_reads_embeds)
        {
            expectSame(text, decoder, "language_embeds");
            from_text.emplace_back("language_embeds");
        }
        std::vector<std::string> shared = from_image;
        shared.insert(shared.end(), from_text.begin(), from_text.end());
        decoder.allocate(shared);
        for (const std::string& name : from_image)
        {
            decoder.bind(name, image.at(name));
        }
        text.allocate({ "language_mask", "language_features", "language_embeds" });
        if (!decoder_reads_embeds)
        {
            scratch_embeds = DeviceBuffer(text.bytes("language_embeds"), "text/language_embeds");
            text.bind("language_embeds", scratch_embeds.get());
        }
        host_image = PinnedBuffer(image.bytes("image"), "image/image (host)");
        host_scores.resize(decoder.bytes("scores"));
        const nvinfer1::Dims mask_dims = decoder.engine->getTensorShape("mask_logits");
        queries                        = static_cast<std::size_t>(mask_dims.d[1]);
        mask_size_px                   = static_cast<int>(mask_dims.d[2]);
        mask_bytes                     = static_cast<std::size_t>(mask_size_px) *
                     static_cast<std::size_t>(mask_size_px) *
                     elementSize(decoder.type("mask_logits"));
        host_masks = PinnedBuffer(queries * mask_bytes, "decoder/mask_logits (host)");
        scores.resize(queries);
    }

    // The engines must be the three graphs of one export: the buffers are sized from them.
    void checkTensors() const
    {
        expectTensor(
            image,
            "image",
            ElementType::kFloat32,
            std::size_t{ 3 } * kInputSizePx * kInputSizePx);
        expectTensor(text, "tokens", ElementType::kInt64, kContextLength);
        for (const char* tensor : { "fpn0", "fpn1", "fpn2", "pos2" })
        {
            expectSame(image, decoder, tensor);
        }
        for (const char* tensor : { "language_mask", "language_features" })
        {
            expectSame(text, decoder, tensor);
        }
        if (!text.has("language_embeds") || !decoder.has("scores") || !decoder.has("mask_logits"))
        {
            throw std::runtime_error(
                "The text encoder or decoder lacks an output the engine reads: export again");
        }
    }

    void shareActivationMemory()
    {
        const std::array<const Graph*, 3> graphs{ &image, &text, &decoder };
        std::int64_t                      largest = 0;
        std::string                       sizes;
        for (const Graph* g : graphs)
        {
            const std::int64_t bytes = g->engine->getDeviceMemorySizeV2();
            largest                  = std::max(largest, bytes);
            sizes += std::format(" {} {:.0f} MiB", g->name, static_cast<double>(bytes) / 1048576.0);
        }
        activation = DeviceBuffer(static_cast<std::size_t>(largest), "activation memory");
        for (const Graph* g : graphs)
        {
            g->context->setDeviceMemoryV2(activation.get(), g->engine->getDeviceMemorySizeV2());
        }
        std::cerr
            << std::format("[sam3] activation memory:{}, shared block of the largest\n", sizes);
    }

    // Text features of a prompt, computed on first use.
    const Prompt& prompt(const std::string& phrase)
    {
        const auto it = prompts.find(phrase);
        if (it != prompts.end())
        {
            return it->second;
        }
        if (prompts.size() >= max_cached_prompts)
        {
            prompts.clear();
        }
        const std::vector<std::int64_t> tokens = tokenizer.encode(phrase, kContextLength);
        Prompt p{ .mask = DeviceBuffer(text.bytes("language_mask"), "prompt language_mask"),
                  .features =
                      DeviceBuffer(text.bytes("language_features"), "prompt language_features"),
                  .embeds =
                      decoder_reads_embeds ?
                          DeviceBuffer(text.bytes("language_embeds"), "prompt language_embeds") :
                          DeviceBuffer{} };
        check(
            cudaMemcpyAsync(
                text.at("tokens"),
                tokens.data(),
                tokens.size() * sizeof(std::int64_t),
                cudaMemcpyHostToDevice,
                stream.get()),
            "copy of text/tokens");
        text.bind("language_mask", p.mask.get());
        text.bind("language_features", p.features.get());
        if (decoder_reads_embeds)
        {
            text.bind("language_embeds", p.embeds.get());
        }
        text.run(stream.get());
        return prompts.emplace(phrase, std::move(p)).first->second;
    }
};

Sam3Engine::Sam3Engine(const EngineConfig& config)
  : impl_(std::make_unique<Impl>(config))
{}

Sam3Engine::~Sam3Engine() = default;

const Timing& Sam3Engine::timing() const noexcept { return impl_->timing; }

std::vector<Instance>
Sam3Engine::segment(const cv::Mat& rgb, std::span<const std::string> prompts, float min_score)
{
    if (rgb.empty() || rgb.type() != CV_8UC3)
    {
        throw std::invalid_argument("SAM 3 needs a non-empty CV_8UC3 RGB image");
    }
    Impl& m     = *impl_;
    m.timing    = {};
    auto  start = Clock::now();
    auto* host  = static_cast<float*>(m.host_image.get());
    preprocessImage(rgb, m.resized, m.normalised, host);
    check(
        cudaMemcpyAsync(
            m.image.at("image"),
            host,
            m.image.bytes("image"),
            cudaMemcpyHostToDevice,
            m.stream.get()),
        "copy of image/image");
    m.timing.preprocess_ms = millisecondsSince(start);

    start = Clock::now();
    m.image.run(m.stream.get());
    check(cudaStreamSynchronize(m.stream.get()), "image encoder");
    m.timing.image_encoder_ms = millisecondsSince(start);

    std::vector<Instance> instances;
    const ElementType     score_type = m.decoder.type("scores");
    const ElementType     mask_type  = m.decoder.type("mask_logits");
    cv::Mat               logits(m.mask_size_px, m.mask_size_px, CV_32F);
    cv::Mat               upsampled;
    auto*                 host_masks = static_cast<unsigned char*>(m.host_masks.get());
    const auto* device_masks = static_cast<const unsigned char*>(m.decoder.at("mask_logits"));
    for (const std::string& phrase : prompts)
    {
        start                 = Clock::now();
        const Impl::Prompt& p = m.prompt(phrase);
        check(cudaStreamSynchronize(m.stream.get()), "text encoder");
        m.timing.text_encoder_ms += millisecondsSince(start);

        start = Clock::now();
        m.decoder.bind("language_mask", p.mask.get());
        m.decoder.bind("language_features", p.features.get());
        if (m.decoder_reads_embeds)
        {
            m.decoder.bind("language_embeds", p.embeds.get());
        }
        m.decoder.run(m.stream.get());
        check(
            cudaMemcpyAsync(
                m.host_scores.data(),
                m.decoder.at("scores"),
                m.host_scores.size(),
                cudaMemcpyDeviceToHost,
                m.stream.get()),
            "copy of decoder/scores");
        check(cudaStreamSynchronize(m.stream.get()), "decoder");
        m.timing.decoder_ms += millisecondsSince(start);

        start = Clock::now();
        toFloats(m.host_scores.data(), score_type, m.scores);
        // The accepted queries' masks come over in one batch.
        std::vector<std::size_t> accepted;
        for (std::size_t q = 0; q < m.queries; ++q)
        {
            if (m.scores[q] >= min_score)
            {
                check(
                    cudaMemcpyAsync(
                        host_masks + (q * m.mask_bytes),
                        device_masks + (q * m.mask_bytes),
                        m.mask_bytes,
                        cudaMemcpyDeviceToHost,
                        m.stream.get()),
                    "copy of decoder/mask_logits");
                accepted.push_back(q);
            }
        }
        check(cudaStreamSynchronize(m.stream.get()), "copy of the masks");
        const std::size_t first = instances.size();
        for (const std::size_t q : accepted)
        {
            toFloats(
                host_masks + (q * m.mask_bytes),
                mask_type,
                std::span<float>(logits.ptr<float>(), logits.total()));
            const std::optional<MaskCrop> crop = maskFromLogits(logits, rgb.size(), upsampled);
            if (!crop)
            {
                continue;
            }
            instances.push_back({ phrase, m.scores[q], crop->box, crop->mask });
        }
        sortBestFirst(instances, first);
        m.timing.postprocess_ms += millisecondsSince(start);
    }
    return instances;
}

}  // namespace sam3_inference
