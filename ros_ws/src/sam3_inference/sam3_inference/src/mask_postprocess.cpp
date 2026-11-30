#include "sam3_inference/mask_postprocess.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <opencv2/imgproc.hpp>

namespace sam3_inference
{

std::optional<MaskCrop>
maskFromLogits(const cv::Mat& logits, const cv::Size& image_size, cv::Mat& upsampled)
{
    // As SAM 3: bilinear to the image size, then the sigmoid above 0.5, i.e. logits above 0.
    cv::resize(logits, upsampled, image_size, 0.0, 0.0, cv::INTER_LINEAR);
    const cv::Mat  full = upsampled > 0.0F;
    const cv::Rect box  = cv::boundingRect(full);
    if (box.area() == 0)
    {
        return std::nullopt;
    }
    return MaskCrop{ box, full(box).clone() };
}

void sortBestFirst(std::vector<Instance>& instances, std::size_t first)
{
    // Best first within the prompt, whatever order the decoder's queries come in.
    std::stable_sort(
        std::next(instances.begin(), static_cast<std::ptrdiff_t>(first)),
        instances.end(),
        [](const Instance& a, const Instance& b) { return a.score > b.score; });
}

}  // namespace sam3_inference
