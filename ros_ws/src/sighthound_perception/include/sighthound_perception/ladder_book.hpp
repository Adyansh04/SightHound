/**
 * @file ladder_book.hpp
 * @brief The list of ladders on /ladders: canopy's objects under stable ids with the stance rule,
 *        the local fits and the vision model's answers merged in, twin tracks left out, and the
 *        floor a ladder not known to stand must be kept off.
 */

#pragma once

#include <canopy_msgs/msg/world_object_array.hpp>
#include <cstddef>
#include <map>
#include <set>
#include <sighthound_msgs/msg/ladder.hpp>
#include <sighthound_msgs/msg/ladder_array.hpp>
#include <sighthound_msgs/msg/view_gap.hpp>
#include <string>
#include <utility>
#include <vector>

#include "sighthound_perception/footprint.hpp"
#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

/// What decides which of canopy's objects are ladders and what their stance is.
struct BookParams
{
    std::string label = "ladder";  ///< canopy's label for a ladder.
    double min_extent_m = 0.5;     ///< Smaller objects are not ladders, m.
    StanceRule stance;             ///< The shape rule for canopy's boxes.
    DuplicateRule duplicate;       ///< When two tracks are one ladder.
};

/**
 * @class LadderBook
 * @brief Keeps the ladders of the semantic map and the entries /ladders publishes.
 * @details A ladder once listed stays listed while canopy still has its object, even if the
 *          object's label flips to a look-alike or its box shrinks: it then has no stance, so its
 *          floor stays keepout, and a note says why. Each change to what is published is noted
 *          once, for the node to log.
 */
class LadderBook
{
public:
    /**
     * @brief A book with no ladders.
     * @param[in] params The rules.
     * @param[in] ids    The ids given so far (restored from a file, or empty).
     */
    LadderBook(BookParams params, LadderIds ids);

    /**
     * @brief Takes canopy's objects as the map.
     * @param[in] objects The objects canopy confirmed.
     * @return True when a ladder was given a new id, so the ids are worth saving.
     */
    bool update(const canopy_msgs::msg::WorldObjectArray & objects);

    /// Takes the local fits, by id over the ones already held (a restarted localizer sends only
    /// what it has fit since).
    void setLocal(const sighthound_msgs::msg::LadderArray & local);

    /// Takes the vision model's stance answers, replacing the earlier ones.
    void setVlm(const sighthound_msgs::msg::LadderArray & answers);

    /// Takes the views no station served in the last viewpoints request for a ladder.
    void setGaps(
        const std::string & id,
        std::vector<sighthound_msgs::msg::ViewGap> gaps,
        bool one_viewpoint);

    /// The ladders as /ladders publishes them: merged, twin tracks left out.
    [[nodiscard]] const sighthound_msgs::msg::LadderArray & published() const
    {
        return published_;
    }

    /// Every track merged, the twins left in: what the keepout is made from.
    [[nodiscard]] const sighthound_msgs::msg::LadderArray & merged() const
    {
        return merged_;
    }

    /// canopy's ladders alone.
    [[nodiscard]] const sighthound_msgs::msg::LadderArray & map() const
    {
        return map_;
    }

    /// The ids given.
    [[nodiscard]] const LadderIds & ids() const
    {
        return ids_;
    }

    /// The notes made since the last call, each a line for the log.
    [[nodiscard]] std::vector<std::string> takeNotes();

private:
    struct Gaps
    {
        std::vector<sighthound_msgs::msg::ViewGap> gaps;
        bool one_viewpoint = false;
    };

    void rebuild();
    void leaveOut(sighthound_msgs::msg::LadderArray & list);

    BookParams params_;
    LadderIds ids_;
    sighthound_msgs::msg::LadderArray map_;
    sighthound_msgs::msg::LadderArray merged_;
    sighthound_msgs::msg::LadderArray published_;
    std::map<std::string, sighthound_msgs::msg::Ladder> local_;
    std::map<std::string, sighthound_msgs::msg::Ladder> vlm_;
    std::map<std::string, Gaps> gaps_;
    std::set<std::string> listed_;    ///< canopy object ids listed so far and still listed.
    std::set<std::string> retained_;  ///< Of those, the ones kept though no longer ladders.
    std::set<std::pair<std::string, std::string>> twins_;  ///< Pairs already noted as one ladder.
    std::vector<std::string> notes_;
};

/// A ladder's keepout box and the id it is tracked under.
struct KeepoutBox
{
    std::string id;
    Footprint box;
};

/**
 * @brief The floor ladders not known from their shape to stand must be kept off.
 * @details Lying ones, unknown ones, which may lie, and ones only a model called upright. canopy's
 *          box counts beside a local fit's until the fit has converged, since a long lying
 *          ladder's first views may see only part of it.
 * @param[in] merged   LadderBook::merged(): every track, twins included, so a twin that is lying
 *                     or unknown still has its keepout when the other is upright.
 * @param[in] map      LadderBook::map(): canopy's boxes.
 * @param[in] margin_m Added round each box, m.
 * @return The boxes, margin included.
 */
[[nodiscard]] std::vector<KeepoutBox> keepoutBoxes(
    const sighthound_msgs::msg::LadderArray & merged,
    const sighthound_msgs::msg::LadderArray & map,
    double margin_m);

}  // namespace sighthound_perception
