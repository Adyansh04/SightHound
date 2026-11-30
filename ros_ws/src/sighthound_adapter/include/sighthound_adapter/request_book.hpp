#ifndef SIGHTHOUND_ADAPTER_REQUEST_BOOK_HPP
#define SIGHTHOUND_ADAPTER_REQUEST_BOOK_HPP

/**
 * @file request_book.hpp
 * @brief Request ids and the requests that still await an answer.
 */

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>

#include "sighthound_adapter/sport_logic.hpp"

namespace sighthound_adapter
{

/**
 * @brief Numbers sport requests and remembers which API each unanswered one called.
 * @details Not thread-safe: the caller serialises its use.
 */
class RequestBook
{
public:
    /// Requests awaiting an answer; the oldest is dropped beyond it so a silent robot cannot grow
    /// the map.
    static constexpr std::size_t kMaxPending = 256;

    /**
     * @brief The id for a new request, starting from 1.
     * @param noreply  A request without an answer is not remembered.
     */
    [[nodiscard]] std::int64_t issue(SportApi api, bool noreply);

    /**
     * @brief Forgets the request with this id.
     * @return The API it called, or std::nullopt if the id is unknown.
     */
    [[nodiscard]] std::optional<std::int64_t> take(std::int64_t id);

    /// Number of requests awaiting an answer.
    [[nodiscard]] std::size_t pending() const;

private:
    std::int64_t next_id_ = 1;
    std::map<std::int64_t, std::int64_t> pending_;
};

}  // namespace sighthound_adapter

#endif  // SIGHTHOUND_ADAPTER_REQUEST_BOOK_HPP
