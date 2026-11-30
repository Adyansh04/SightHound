/**
 * @file index_keeper.hpp
 * @brief Keeps the files that follow the ladder list, free of ROS: each ladder's index.json
 *        (rewritten when its box, model, flags or gaps changed) and found.json.
 */

#pragma once

#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "sighthound_inspection/image_index.hpp"

namespace sighthound_inspection
{

/// A ladder of the /ladders list.
struct LadderEntry
{
    std::string id;
    LadderBox box;
};

/// What rewriting one stale index came to.
struct RefreshResult
{
    std::string ladder_id;
    std::optional<std::string> error;  ///< Why it was not written; none when it was.
};

/**
 * @class IndexKeeper
 * @brief Writes the image indexes and found.json under an evidence directory; thread safe.
 */
class IndexKeeper
{
public:
    /// The newest box of a ladder, none when it is not on the list.
    using NewestBox = std::function<std::optional<LadderBox>(const std::string &)>;

    /**
     * @brief Sets up the keeper.
     * @param[in] root        The run's evidence directory.
     * @param[in] rule        The image index's bands and the box share a frame needs.
     * @param[in] refresh_m   A box moved this far rewrites its index, m.
     * @param[in] refresh_rad Or turned this far, rad.
     */
    IndexKeeper(
        std::filesystem::path root, const IndexRule & rule, double refresh_m, double refresh_rad);

    /**
     * @brief Rewrites a ladder's index.json from its sidecars and its newest box. The box is
     *        taken inside the index lock: a refresh between the two would else be overwritten by
     *        this older one.
     * @param[in] ladder_id The ladder.
     * @param[in] newest    Gives a ladder's newest box.
     * @return Why it could not, which fails a capture; none when written.
     */
    [[nodiscard]] std::optional<std::string> writeIndex(
        const std::string & ladder_id, const NewestBox & newest);

    /**
     * @brief Writes found.json, every ladder with its box, so the protocol has a row for one the
     *        patrol never reached; only when the list changed.
     * @param[in] ladders The list.
     * @return Why it could not be written; none otherwise.
     */
    [[nodiscard]] std::optional<std::string> writeFound(const std::vector<LadderEntry> & ladders);

    /**
     * @brief Rewrites the index of every ladder that changed since its index was written.
     * @param[in] ladders The list.
     * @param[in] newest  Gives a ladder's newest box.
     * @return One result per index rewritten, in list order.
     */
    [[nodiscard]] std::vector<RefreshResult> refreshIndexes(
        const std::vector<LadderEntry> & ladders, const NewestBox & newest);

private:
    std::filesystem::path root_;
    IndexRule rule_;
    double refresh_m_;
    double refresh_rad_;
    std::mutex index_mutex_;                    // Guards writing the indexes and indexed_.
    std::map<std::string, LadderBox> indexed_;  // The box each ladder's index was written with.
    std::string found_written_;                 // found.json as last written.
};

}  // namespace sighthound_inspection
