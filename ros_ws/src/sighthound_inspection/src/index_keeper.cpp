#include "sighthound_inspection/index_keeper.hpp"

#include <exception>
#include <format>
#include <nlohmann/json.hpp>
#include <system_error>
#include <utility>

#include "sighthound_inspection/evidence.hpp"

namespace sighthound_inspection
{

IndexKeeper::IndexKeeper(
    std::filesystem::path root, const IndexRule & rule, double refresh_m, double refresh_rad)
    : root_(std::move(root)), rule_(rule), refresh_m_(refresh_m), refresh_rad_(refresh_rad)
{}

std::optional<std::string> IndexKeeper::writeIndex(
    const std::string & ladder_id, const NewestBox & newest)
{
    const std::lock_guard<std::mutex> lock(index_mutex_);
    const std::optional<LadderBox> ladder = newest(ladder_id);
    if (!ladder)
    {
        return std::format("{} is not on /ladders: its image index is not written", ladder_id);
    }
    const std::filesystem::path folder = root_ / ladder_id;
    try
    {
        writeImageIndex(folder, imageIndex(folder, ladder_id, *ladder, rule_));
    }
    catch (const std::exception & error)
    {
        return std::format("{}'s image index not written: {}", ladder_id, error.what());
    }
    indexed_[ladder_id] = *ladder;
    return std::nullopt;
}

std::optional<std::string> IndexKeeper::writeFound(const std::vector<LadderEntry> & ladders)
{
    nlohmann::json objects = nlohmann::json::array();
    for (const LadderEntry & entry : ladders)
    {
        const LadderBox & box = entry.box;
        objects.push_back(
            {{"id", entry.id},
             {"pose", {box.centre_m[0], box.centre_m[1], box.centre_m[2], box.yaw_rad}},
             {"size", box.size_m},
             {"gaps", gapsJson(box.gaps)}});
    }
    const std::string text = nlohmann::json{{"objects", objects}}.dump(
        2, ' ', false, nlohmann::json::error_handler_t::replace);
    if (text == found_written_)
    {
        return std::nullopt;
    }
    std::error_code made;
    std::filesystem::create_directories(root_, made);
    if (auto error = writeFileAtomically(root_ / "found.json", text))
    {
        return error;
    }
    found_written_ = text;
    return std::nullopt;
}

std::vector<RefreshResult> IndexKeeper::refreshIndexes(
    const std::vector<LadderEntry> & ladders, const NewestBox & newest)
{
    std::vector<RefreshResult> results;
    for (const LadderEntry & entry : ladders)
    {
        bool stale = false;
        {
            const std::lock_guard<std::mutex> lock(index_mutex_);
            const auto it = indexed_.find(entry.id);
            stale =
                it != indexed_.end() && indexStale(it->second, entry.box, refresh_m_, refresh_rad_);
        }
        if (stale)
        {
            results.push_back({.ladder_id = entry.id, .error = writeIndex(entry.id, newest)});
        }
    }
    return results;
}

}  // namespace sighthound_inspection
