/**
 * @file ladder_book.cpp
 * @brief The ladders of the semantic map under stable ids, merged and de-duplicated.
 */

#include "sighthound_perception/ladder_book.hpp"

#include <algorithm>
#include <canopy_msgs/msg/world_object.hpp>
#include <cstddef>
#include <cstdint>
#include <format>
#include <string>
#include <utility>
#include <vector>

#include "sighthound_perception/ladder_index.hpp"
#include "sighthound_perception/ladder_msgs.hpp"
#include "sighthound_perception/stance.hpp"

namespace sighthound_perception
{

using canopy_msgs::msg::WorldObject;
using canopy_msgs::msg::WorldObjectArray;
using sighthound_msgs::msg::Ladder;
using sighthound_msgs::msg::LadderArray;
using sighthound_msgs::msg::ViewGap;

namespace
{

/// Ids ordered by their number, so "L10" follows "L9".
std::pair<std::size_t, std::string> numberOf(const Ladder & ladder)
{
    return {ladder.id.size(), ladder.id};
}

}  // namespace

LadderBook::LadderBook(BookParams params, LadderIds ids)
    : params_(std::move(params)), ids_(std::move(ids))
{}

bool LadderBook::update(const WorldObjectArray & objects)
{
    LadderArray out;
    out.header = objects.header;
    bool given_new = false;
    std::set<std::string> present;
    for (const WorldObject & object : objects.objects)
    {
        present.insert(object.id);
        const bool removed = object.state == WorldObject::STATE_REMOVED;
        // A fragment canopy confirmed apart from its ladder would list that ladder twice.
        const bool is_ladder =
            object.label == params_.label && !removed
            && !tooSmall(
                {.length = object.size.x, .width = object.size.y, .height = object.size.z},
                params_.min_extent_m);
        const bool listed = listed_.contains(object.id);
        if (!is_ladder && !(listed && !removed))
        {
            if (listed)
            {
                notes_.push_back(std::format(
                    "{} ({}) left /ladders: canopy removed the object",
                    ids_.idOf(object.id),
                    object.id));
                listed_.erase(object.id);
                retained_.erase(object.id);
            }
            continue;
        }
        Ladder ladder;
        const std::size_t given = ids_.size();
        ladder.id = ids_.idOf(object.id);
        given_new = given_new || ids_.size() != given;
        ladder.object_id = object.id;
        ladder.class_name = object.label;
        ladder.confidence = object.confidence;
        ladder.pose = object.pose;
        ladder.size = object.size;
        ladder.observations = object.observations;
        ladder.first_seen = object.first_seen;
        ladder.last_seen = object.last_seen;
        ladder.stance_source = Ladder::STANCE_FROM_SHAPE;
        ladder.pose_source = Ladder::POSE_MAP;
        if (is_ladder)
        {
            const StanceResult stance = stanceOf(
                std::max(object.size.x, object.size.y),
                std::min(object.size.x, object.size.y),
                object.size.z,
                object.observations,
                params_.stance);
            ladder.stance = static_cast<std::uint8_t>(stance.stance);
            ladder.stance_confidence = static_cast<float>(stance.confidence);
            retained_.erase(object.id);
        }
        else
        {
            // No longer a ladder by label or size, but listed before: it stays, stance unknown,
            // so its floor stays keepout until canopy removes the object.
            ladder.stance = Ladder::STANCE_UNKNOWN;
            if (retained_.insert(object.id).second)
            {
                notes_.push_back(std::format(
                    "{} ({}) kept on /ladders though canopy now has it as '{}', {:.2f} x {:.2f} x "
                    "{:.2f} m",
                    ladder.id,
                    object.id,
                    object.label,
                    object.size.x,
                    object.size.y,
                    object.size.z));
            }
        }
        listed_.insert(object.id);
        out.ladders.push_back(std::move(ladder));
    }
    // An object canopy no longer lists at all leaves the book too.
    for (auto it = listed_.begin(); it != listed_.end();)
    {
        if (!present.contains(*it))
        {
            notes_.push_back(std::format(
                "{} ({}) left /ladders: canopy no longer lists the object", ids_.idOf(*it), *it));
            retained_.erase(*it);
            it = listed_.erase(it);
        }
        else
        {
            ++it;
        }
    }
    map_ = std::move(out);
    rebuild();
    return given_new;
}

void LadderBook::setLocal(const LadderArray & local)
{
    for (const Ladder & ladder : local.ladders)
    {
        local_[ladder.id] = ladder;
    }
    rebuild();
}

void LadderBook::setVlm(const LadderArray & answers)
{
    vlm_.clear();
    for (const Ladder & ladder : answers.ladders)
    {
        vlm_[ladder.id] = ladder;
    }
    rebuild();
}

void LadderBook::setGaps(const std::string & id, std::vector<ViewGap> gaps, bool one_viewpoint)
{
    gaps_[id] = {.gaps = std::move(gaps), .one_viewpoint = one_viewpoint};
    rebuild();
}

std::vector<std::string> LadderBook::takeNotes()
{
    return std::exchange(notes_, {});
}

void LadderBook::rebuild()
{
    merged_ = map_;
    for (Ladder & ladder : merged_.ladders)
    {
        if (const auto local = local_.find(ladder.id); local != local_.end())
        {
            ladder = mergeLocal(ladder, local->second);
        }
        if (const auto vlm = vlm_.find(ladder.id); vlm != vlm_.end())
        {
            ladder = mergeVlm(ladder, vlm->second);
        }
        if (const auto gaps = gaps_.find(ladder.id); gaps != gaps_.end())
        {
            ladder.gaps = gaps->second.gaps;
            ladder.one_viewpoint = gaps->second.one_viewpoint;
        }
    }
    published_ = merged_;
    leaveOut(published_);
}

/// Leaves out a track that is another's ladder again: the same library model on the same spot.
/// The track with the lower number stays: it may be inspected already. Every track is compared
/// with every other as listed, so the outcome does not depend on their order.
void LadderBook::leaveOut(LadderArray & list)
{
    auto & ladders = list.ladders;
    std::vector<bool> drop(ladders.size(), false);
    for (std::size_t later = 0; later < ladders.size(); ++later)
    {
        for (std::size_t earlier = 0; earlier < ladders.size() && !drop[later]; ++earlier)
        {
            const Ladder & a = ladders[earlier];
            const Ladder & b = ladders[later];
            if (a.model.empty() || a.model != b.model || numberOf(a) >= numberOf(b)
                || !sameLadder(footprintOf(a), footprintOf(b), params_.duplicate))
            {
                continue;
            }
            drop[later] = true;
            if (twins_.emplace(a.id, b.id).second)
            {
                notes_.push_back(std::format(
                    "{} is {} again (same {} on the same spot): left out", b.id, a.id, b.model));
            }
        }
    }
    std::size_t at = 0;
    std::erase_if(ladders, [&](const Ladder &) { return drop[at++]; });
}

std::vector<KeepoutBox> keepoutBoxes(
    const LadderArray & merged, const LadderArray & map, double margin_m)
{
    std::vector<KeepoutBox> boxes;
    for (const Ladder & ladder : merged.ladders)
    {
        if (ladder.stance == Ladder::STANCE_UPRIGHT
            && ladder.stance_source == Ladder::STANCE_FROM_SHAPE)
        {
            continue;
        }
        const auto canopy = std::ranges::find(map.ladders, ladder.id, &Ladder::id);
        // Until a fit has converged, its ends may fall short of a long lying ladder's: it is
        // stretched along its length to canopy's box (never sideways, where the stations are).
        Footprint box = ladder.pose_source == Ladder::POSE_LOCAL && !ladder.converged
                                && canopy != map.ladders.end()
                            ? stretchAlong(footprintOf(ladder), footprintOf(*canopy))
                            : footprintOf(ladder);
        box.length += 2.0 * margin_m;
        box.width += 2.0 * margin_m;
        boxes.push_back({ladder.id, box});
    }
    return boxes;
}

}  // namespace sighthound_perception
