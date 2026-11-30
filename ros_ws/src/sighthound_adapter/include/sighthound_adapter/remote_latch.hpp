#ifndef SIGHTHOUND_ADAPTER_REMOTE_LATCH_HPP
#define SIGHTHOUND_ADAPTER_REMOTE_LATCH_HPP

/**
 * @file remote_latch.hpp
 * @brief Turns the remote's button words into stop and resume events.
 */

#include <cstdint>

namespace sighthound_adapter
{

/**
 * @brief What a button word asks of the adapter.
 */
enum class RemoteAction : std::uint8_t
{
    kNone,
    kStop,
    kResume,
};

/**
 * @brief The result of one button word.
 */
struct RemoteEvent
{
    /// This is the first word ever seen.
    bool first = false;
    RemoteAction action = RemoteAction::kNone;
};

/**
 * @brief Detects the e-stop and resume combinations completing in a stream of button words.
 */
class RemoteLatch
{
public:
    RemoteLatch(std::uint16_t estop_mask, std::uint16_t resume_mask);

    /**
     * @brief Takes the remote's buttons at its latest message.
     * @details A completed e-stop combination stops, in any order its buttons went down. A
     *          completed resume combination resumes, only while @p stopped and while the e-stop
     *          combination is not held: the e-stop wins while both are held.
     * @param keys     The keys word (see remoteKeys()).
     * @param stopped  Whether the adapter is stopped.
     */
    [[nodiscard]] RemoteEvent onKeys(std::uint16_t keys, bool stopped);

private:
    std::uint16_t estop_mask_;
    std::uint16_t resume_mask_;
    std::uint16_t keys_ = 0;
    bool seen_ = false;
};

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_REMOTE_LATCH_HPP
