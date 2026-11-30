#include "sighthound_adapter/request_book.hpp"

namespace sighthound_adapter
{

std::int64_t RequestBook::issue(SportApi api, bool noreply)
{
    const std::int64_t id = next_id_++;
    if (!noreply)
    {
        pending_[id] = static_cast<std::int64_t>(api);
        if (pending_.size() > kMaxPending)
        {
            pending_.erase(pending_.begin());
        }
    }
    return id;
}

std::optional<std::int64_t> RequestBook::take(std::int64_t id)
{
    const auto it = pending_.find(id);
    if (it == pending_.end())
    {
        return std::nullopt;
    }
    const std::int64_t api = it->second;
    pending_.erase(it);
    return api;
}

std::size_t RequestBook::pending() const
{
    return pending_.size();
}

}  // namespace sighthound_adapter
