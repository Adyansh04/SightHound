#include "sighthound_adapter/remote_latch.hpp"

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

RemoteLatch::RemoteLatch(std::uint16_t estop_mask, std::uint16_t resume_mask)
    : estop_mask_(estop_mask), resume_mask_(resume_mask)
{}

RemoteEvent RemoteLatch::onKeys(std::uint16_t keys, bool stopped)
{
    RemoteEvent event;
    if (!seen_)
    {
        seen_ = true;
        event.first = true;
    }
    if (comboWentDown(keys_, keys, estop_mask_))
    {
        event.action = RemoteAction::kStop;
    }
    else if (
        stopped && (keys & estop_mask_) != estop_mask_ && comboWentDown(keys_, keys, resume_mask_))
    {
        event.action = RemoteAction::kResume;
    }
    keys_ = keys;
    return event;
}

}  // namespace sighthound_adapter
