/**
 * @file test_ladder_book.cpp
 * @brief The list on /ladders: which of canopy's objects are ladders, what keeps one listed, which
 *        twins are left out, and which ladders get a keepout.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <canopy_msgs/msg/world_object.hpp>
#include <string>
#include <vector>

#include "sighthound_perception/ladder_book.hpp"
#include "sighthound_perception/ladder_msgs.hpp"

namespace sighthound_perception
{
namespace
{

using canopy_msgs::msg::WorldObject;
using canopy_msgs::msg::WorldObjectArray;
using sighthound_msgs::msg::Ladder;
using sighthound_msgs::msg::LadderArray;

WorldObject object(
    const std::string & id,
    const std::string & label,
    double x,
    double y,
    double length,
    double height)
{
    WorldObject o;
    o.id = id;
    o.label = label;
    o.state = WorldObject::STATE_ACTIVE;
    o.pose.position.x = x;
    o.pose.position.y = y;
    o.pose.position.z = height / 2.0;
    o.pose.orientation.w = 1.0;
    o.size.x = length;
    o.size.y = std::min(0.6, length);
    o.size.z = height;
    o.observations = 10;
    return o;
}

WorldObjectArray objects(std::vector<WorldObject> list)
{
    WorldObjectArray out;
    out.header.frame_id = "map";
    out.objects = std::move(list);
    return out;
}

bool lists(const LadderArray & array, const std::string & id)
{
    return std::ranges::any_of(array.ladders, [&](const Ladder & l) { return l.id == id; });
}

/// A local fit's entry for a ladder: the same box, a model, and the stance given.
Ladder fitted(const LadderBook & book, const std::string & id, const std::string & model)
{
    const auto at = std::ranges::find(book.map().ladders, id, &Ladder::id);
    Ladder local = *at;
    local.pose_source = Ladder::POSE_LOCAL;
    local.converged = true;
    local.model = model;
    local.stance = Ladder::STANCE_UPRIGHT;
    local.stance_source = Ladder::STANCE_FROM_SHAPE;
    return local;
}

TEST(LadderBook, ListsOnlyLaddersAndGivesIdsInTheOrderSeen)
{
    LadderBook book(BookParams{}, LadderIds{});
    EXPECT_TRUE(book.update(objects(
        {object("O5", "ladder", 0, 0, 1.8, 2.5),
         object("O6", "chair", 3, 0, 1.0, 1.0),
         object("O7", "ladder", 6, 0, 1.8, 2.5),
         object("O8", "ladder", 9, 0, 0.3, 0.3)})));
    ASSERT_EQ(book.published().ladders.size(), 2U);
    EXPECT_EQ(book.published().ladders[0].id, "L1");
    EXPECT_EQ(book.published().ladders[1].id, "L2");
    EXPECT_EQ(book.published().ladders[0].stance, Ladder::STANCE_UPRIGHT);
    // The same objects again: no new ids to save.
    EXPECT_FALSE(book.update(objects({object("O5", "ladder", 0, 0, 1.8, 2.5)})));
}

TEST(LadderBook, ALadderWhoseLabelFlipsStaysListedWithUnknownStanceAndAKeepoutAndOneNote)
{
    LadderBook book(BookParams{}, LadderIds{});
    book.update(objects({object("O1", "ladder", 0, 0, 1.8, 2.5)}));
    ASSERT_TRUE(lists(book.published(), "L1"));
    // canopy's vote flips to a look-alike phrase.
    book.update(objects({object("O1", "tripod", 0, 0, 1.8, 2.5)}));
    ASSERT_TRUE(lists(book.published(), "L1"));
    EXPECT_EQ(book.published().ladders[0].stance, Ladder::STANCE_UNKNOWN);
    const auto notes = book.takeNotes();
    ASSERT_EQ(notes.size(), 1U);
    EXPECT_NE(notes[0].find("tripod"), std::string::npos);
    EXPECT_EQ(keepoutBoxes(book.merged(), book.map(), 0.1).size(), 1U);
    // Once only, and not for an object that was never a ladder.
    book.update(
        objects({object("O1", "tripod", 0, 0, 1.8, 2.5), object("O2", "tripod", 5, 0, 1.8, 2.5)}));
    EXPECT_TRUE(book.takeNotes().empty());
    EXPECT_FALSE(lists(book.published(), "L2"));
}

TEST(LadderBook, ALadderLeavesWhenCanopyRemovesOrForgetsItAndSaysSo)
{
    LadderBook book(BookParams{}, LadderIds{});
    book.update(
        objects({object("O1", "ladder", 0, 0, 1.8, 2.5), object("O2", "ladder", 5, 0, 1.8, 2.5)}));
    WorldObject gone = object("O1", "ladder", 0, 0, 1.8, 2.5);
    gone.state = WorldObject::STATE_REMOVED;
    book.update(objects({gone}));
    EXPECT_TRUE(book.published().ladders.empty());
    const auto notes = book.takeNotes();
    ASSERT_EQ(notes.size(), 2U);  // L1 removed, L2 no longer listed
    EXPECT_NE(notes[0].find("L1"), std::string::npos);
    EXPECT_NE(notes[1].find("L2"), std::string::npos);
}

TEST(LadderBook, TwinsAreLeftOutWhateverTheOrderOfTheTracks)
{
    LadderBook book(BookParams{}, LadderIds{});
    const WorldObject x = object("OX", "ladder", 20, 0, 1.8, 2.5);
    const WorldObject a = object("OA", "ladder", 0.0, 0, 1.8, 2.5);
    const WorldObject b = object("OB", "ladder", 0.25, 0, 1.8, 2.5);
    const WorldObject c = object("OC", "ladder", 0.5, 0, 1.8, 2.5);
    book.update(objects({x, a, b, c}));  // L1 L2 L3 L4
    LadderArray local;
    for (const char * id : {"L2", "L3", "L4"})
    {
        local.ladders.push_back(fitted(book, id, "m1"));
    }
    book.setLocal(local);
    // A and B are one ladder, B and C are one ladder, A and C are not close enough alone: C is
    // B's twin and so A's. Listed in another order, the answer must stay.
    book.update(objects({x, b, a, c}));
    ASSERT_EQ(book.published().ladders.size(), 2U);
    EXPECT_TRUE(lists(book.published(), "L1"));
    EXPECT_TRUE(lists(book.published(), "L2"));
    // L3 is L2 again, and L4 is L3 again: each pair noted once, not at every publish.
    EXPECT_EQ(book.takeNotes().size(), 2U);
}

TEST(Keepout, ALyingTwinKeepsItsKeepoutWhenTheTrackListedIsUpright)
{
    LadderBook book(BookParams{}, LadderIds{});
    book.update(objects(
        {object("OA", "ladder", 0.0, 0, 1.8, 2.5), object("OB", "ladder", 0.2, 0, 1.8, 0.3)}));
    LadderArray local;
    Ladder upright = fitted(book, "L1", "m1");
    Ladder lying = fitted(book, "L2", "m1");
    lying.stance = Ladder::STANCE_LYING;
    local.ladders = {upright, lying};
    book.setLocal(local);
    // The lying twin is left out of /ladders...
    ASSERT_EQ(book.published().ladders.size(), 1U);
    EXPECT_EQ(book.published().ladders[0].id, "L1");
    // ...but its floor is still kept off.
    const auto boxes = keepoutBoxes(book.merged(), book.map(), 0.1);
    ASSERT_EQ(boxes.size(), 1U);
    EXPECT_EQ(boxes[0].id, "L2");
    EXPECT_NEAR(boxes[0].box.width, 0.6 + 0.2, 1e-9);
}

TEST(Keepout, UprightByShapeHasNoneAndAnUnconvergedFitIsStretchedToCanopysBox)
{
    LadderBook book(BookParams{}, LadderIds{});
    book.update(objects(
        {object("OA", "ladder", 0.0, 0, 1.8, 2.5), object("OB", "ladder", 10.0, 0, 3.0, 0.3)}));
    EXPECT_TRUE(keepoutBoxes(book.merged(), book.map(), 0.0).size() == 1U);
    Ladder fit = fitted(book, "L2", "");
    fit.stance = Ladder::STANCE_LYING;
    fit.converged = false;
    fit.size.x = 2.0;  // the fit saw 2 m of canopy's 3 m
    fit.pose.position.x = 9.5;
    LadderArray local;
    local.ladders = {fit};
    book.setLocal(local);
    const auto boxes = keepoutBoxes(book.merged(), book.map(), 0.0);
    ASSERT_EQ(boxes.size(), 1U);
    EXPECT_NEAR(boxes[0].box.length, 3.0, 1e-9);  // 8.5 to 11.5, the fit alone is 8.5 to 10.5
}

}  // namespace
}  // namespace sighthound_perception
