/**
 * @file test_mission_validator.cpp
 * @brief What a mission may and may not say, against the real catalog and macro library.
 *
 * A skill that is renamed or loses an argument breaks these as well as the drift test.
 */

#include <gmock/gmock.h>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "sighthound_orchestration/catalog.hpp"
#include "sighthound_orchestration/macro_library.hpp"
#include "sighthound_orchestration/mission_validator.hpp"

namespace
{

using sighthound_orchestration::Catalog;
using sighthound_orchestration::Diagnostic;
using sighthound_orchestration::MacroLibrary;
using sighthound_orchestration::MissionValidator;
using sighthound_orchestration::Validation;

/// A whole document around @p tree_body, the way the compiler writes one.
std::string mission(const std::string & tree_body)
{
    return R"(<root BTCPP_format="4" main_tree_to_execute="Mission">
  <BehaviorTree ID="Mission">)"
           + tree_body + R"(</BehaviorTree>
</root>)";
}

MissionValidator makeValidator()
{
    return {
        Catalog::load(std::string(SIGHTHOUND_CONFIG_DIR) + "/catalog.yaml"),
        MacroLibrary::load(std::string(SIGHTHOUND_TREES_DIR) + "/library"),
        {},
    };
}

Validation check(const std::string & xml)
{
    return makeValidator().validate(xml);
}

bool hasCode(const Validation & validation, const std::string & code)
{
    return std::ranges::any_of(
        validation.diagnostics, [&code](const Diagnostic & d) { return d.code == code; });
}

}  // namespace

TEST(MissionValidator, AcceptsTheShippedExploreMission)
{
    std::ifstream in(std::string(SIGHTHOUND_TREES_DIR) + "/missions/explore_site.xml");
    const std::string xml{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};

    const Validation validation = check(xml);

    EXPECT_TRUE(validation.ok()) << validation.diagnostics.front().message;
    EXPECT_LE(validation.worst_case_s, 3600.0);
}

TEST(MissionValidator, AcceptsAMissionOfSeveralSkills)
{
    const Validation validation = check(mission(R"(
    <Timeout msec="900000">
      <Sequence name="mission">
        <Timeout msec="240000">
          <SubTree ID="GoToLadder" name="s1_GoToLadder" ladder="L1" standoff="1.0"/>
        </Timeout>
        <Timeout msec="300000">
          <SubTree ID="LookAround" name="s2_LookAround" headings="0.0;1.57"
                   postures="look_up;neutral" keyframe_s="1.3"/>
        </Timeout>
        <Timeout msec="240000">
          <SubTree ID="GoToPose" name="s3_GoToPose" station="4.30;-5.60;1.5708"/>
        </Timeout>
      </Sequence>
    </Timeout>)"));

    EXPECT_TRUE(validation.ok()) << validation.diagnostics.front().message;
}

TEST(MissionValidator, RefusesAPostureThatIsNotAPreset)
{
    const Validation validation = check(mission(R"(
    <Sequence name="mission">
      <SubTree ID="HoldPosture" name="s1_SetPosture" preset="upside_down"/>
    </Sequence>)"));

    EXPECT_TRUE(hasCode(validation, sighthound_orchestration::code::kBadArg));
}

TEST(MissionValidator, RefusesALeafAMissionMayNotWrite)
{
    // A mission names skills, never the leaves behind them.
    const Validation validation = check(mission(R"(
    <Sequence name="mission"><SetPosture preset="look_up"/></Sequence>)"));

    EXPECT_FALSE(validation.ok());
}

TEST(MissionValidator, RefusesUnboundedLoopsAndScripts)
{
    for (const char * node : {"Repeat", "KeepRunningUntilFailure", "Script", "Parallel"})
    {
        const std::string tag = node;
        const Validation validation =
            check(mission("<Sequence name=\"mission\"><" + tag + "/></Sequence>"));
        EXPECT_FALSE(validation.ok()) << tag;
    }
}

TEST(MissionValidator, RefusesAMissionWorseThanItsLimit)
{
    // Eight explorations in a row are far past the longest a mission may run.
    std::string steps;
    for (int i = 1; i <= 8; ++i)
    {
        steps += R"(<Timeout msec="3120000"><SubTree ID="ExploreSite" name="s)" + std::to_string(i)
                 + R"(_ExploreSite" postures="look_up;neutral" keyframe_s="1.3"/></Timeout>)";
    }

    const Validation validation =
        check(mission("<Sequence name=\"mission\">" + steps + "</Sequence>"));

    EXPECT_TRUE(hasCode(validation, sighthound_orchestration::code::kTooLong));
}

int main(int argc, char ** argv)
{
    ::testing::InitGoogleMock(&argc, argv);
    return RUN_ALL_TESTS();
}
