/**
 * @file pending_requests.hpp
 * @brief The service requests a node has out, with their send times, so one that is never
 *        answered (a crashed server) is given up on instead of waited for.
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sighthound_perception
{

/**
 * @class PendingRequests
 * @brief Request ids and the time each was sent. rclcpp has no request timeout and keeps an
 *        unanswered request in the client's table for good: the node asks which have waited too
 *        long, calls remove_pending_request() for them and reports the failure itself.
 */
class PendingRequests
{
public:
    /**
     * @brief Notes a request as sent.
     * @param[in] id     The request's sequence number.
     * @param[in] sent_s The time it was sent, s.
     */
    void add(std::int64_t id, double sent_s)
    {
        entries_.push_back({id, sent_s});
    }

    /**
     * @brief Notes a request as answered or given up.
     * @param[in] id The request's sequence number.
     * @return True when it was pending.
     */
    bool remove(std::int64_t id)
    {
        const auto at = std::ranges::find(entries_, id, &Entry::id);
        if (at == entries_.end())
        {
            return false;
        }
        entries_.erase(at);
        return true;
    }

    /**
     * @brief Takes out the requests that have waited longer than the limit.
     * @param[in] now_s     The time now, s.
     * @param[in] timeout_s The longest a reply is waited for, s.
     * @return Their ids, oldest first; they are no longer pending. A time that went back counts
     *         as no wait.
     */
    [[nodiscard]] std::vector<std::int64_t> takeExpired(double now_s, double timeout_s)
    {
        std::vector<std::int64_t> out;
        std::erase_if(entries_, [&](const Entry & e) {
            const bool late = now_s - e.sent_s > timeout_s;
            if (late)
            {
                out.push_back(e.id);
            }
            return late;
        });
        return out;
    }

    /// How many requests are out.
    [[nodiscard]] std::size_t size() const
    {
        return entries_.size();
    }

private:
    struct Entry
    {
        std::int64_t id;
        double sent_s;
    };
    std::vector<Entry> entries_;
};

}  // namespace sighthound_perception
