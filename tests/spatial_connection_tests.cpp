#include <cassert>
#include <memory>

#include "core/AudioModules.h"
#include "core/AudioRenderPlan.h"
#include "core/SpatialConnection.h"

using namespace soundtable;

std::string muteKey(const Connection& connection)
{
    return makeConnectionMuteKey(connection, PortSignalKind::kAudio);
}

void testLoopRerouteAcrossInactiveFrame()
{
    Scene scene;
    assert(scene.AddModule(std::make_unique<SequencerModule>("sequencer")));
    assert(scene.AddModule(std::make_unique<OscillatorModule>("instrument")));
    assert(scene.AddModule(std::make_unique<FilterModule>("filter")));
    assert(scene.AddModule(std::make_unique<LoopModule>("loop")));
    assert(scene.AddModule(std::make_unique<OutputModule>(MASTER_OUTPUT_ID)));
    assert(scene.AddConnection({"sequencer", "out", "instrument", "in"}));
    assert(scene.AddConnection({"instrument", "out", "filter", "in"}));

    const Connection master{"loop", "out", MASTER_OUTPUT_ID, "in"};
    const Connection downstream{"loop", "out", "filter", "in"};
    std::unordered_set<std::string> muted{muteKey(master)};
    AudioGraph graph;
    const auto renderedLoop = [&] {
        const auto plan = AudioRenderPlan::Build(graph, [&](const auto& edge) {
            return !muted.contains(muteKey(edge.as_connection()));
        });
        AudioRenderPlan::FrameScratch inputs{}, dryInputs{};
        return plan.render_frame(inputs, dryInputs,
            [](const auto& node, StereoSample input, StereoSample) {
                return node.id == "loop" ? StereoSample{1.0F, 1.0F} : input;
            }, [](const auto&, StereoSample) {}).left;
    };
    graph.RebuildFromScene(scene);
    assert(graph.routes_directly_to_master("loop"));
    assert(renderedLoop() == 0.0F);

    // The projected output can disappear for a tick during a move,
    // without the tracker reporting a lift.
    const std::unordered_set<std::string> active{"sequencer", "instrument", "filter"};
    graph.RebuildFromScene(scene, &active);
    assert(scene.AddConnection(downstream));
    graph.RebuildFromScene(scene);
    assert(!graph.routes_directly_to_master("loop"));
    assert(muted.contains(muteKey(downstream)));
    assert(renderedLoop() == 0.0F);

    assert(scene.RemoveConnection(downstream));
    graph.RebuildFromScene(scene);
    assert(graph.routes_directly_to_master("loop"));
    assert(renderedLoop() == 0.0F);

    muted.erase(muteKey(master));
    assert(scene.AddConnection(downstream));
    graph.RebuildFromScene(scene);
    assert(renderedLoop() == 1.0F);
}

int main()
{
    testLoopRerouteAcrossInactiveFrame();
    Scene scene;
    assert(scene.AddModule(std::make_unique<OscillatorModule>("source")));
    assert(scene.AddModule(std::make_unique<FilterModule>("first")));
    assert(scene.AddModule(std::make_unique<FilterModule>("second")));
    assert(scene.AddModule(std::make_unique<OutputModule>(MASTER_OUTPUT_ID)));

    Connection master{"source", "out", MASTER_OUTPUT_ID, "in"};
    Connection first{"source", "out", "first", "in"};
    const Connection second{"source", "out", "second", "in"};
    std::unordered_set<std::string> muted{muteKey(master)};
    AudioGraph graph;
    const auto update = [&](
        const std::unordered_set<std::string>& toggled = {},
        const std::unordered_set<std::string>& removed = {},
        const std::unordered_set<std::string>* active = nullptr) {
        const auto previous = graph.audio_edges();
        graph.RebuildFromScene(scene, active);
        carrySpatialConnectionMutes(previous, graph.audio_edges_view(), toggled, removed, muted);
    };
    const auto renderedSample = [&] {
        const auto plan = AudioRenderPlan::Build(graph, [&](const auto& edge) {
            return !muted.contains(muteKey(edge.as_connection()));
        });
        AudioRenderPlan::FrameScratch inputs{}, dryInputs{};
        return plan.render_frame(inputs, dryInputs,
            [](const auto& node, StereoSample input, StereoSample) {
                return node.id == "source" ? StereoSample{1.0F, 1.0F} : input;
            },
            [](const auto&, StereoSample) {}).left;
    };

    // Master -> first -> second: the single route stays muted.
    update();
    assert(renderedSample() == 0.0F);
    assert(graph.routes_directly_to_master("source"));

    assert(scene.AddConnection(first));
    update();
    assert(renderedSample() == 0.0F);
    assert(!graph.routes_directly_to_master("source"));
    assert(muted.contains(muteKey(first)));

    assert(scene.RemoveConnection(first));
    assert(scene.AddConnection(second));
    update();
    assert(renderedSample() == 0.0F);
    assert(muted.contains(muteKey(second)));

    // Unmute on a nearby module, then reroute to Master.
    muted.erase(muteKey(second));
    assert(scene.RemoveConnection(second));
    update();
    assert(renderedSample() == 1.0F);
    assert(graph.routes_directly_to_master("source"));

    // A hardlink replacing the only automatic route inherits the mute.
    assert(scene.AddConnection(second));
    update();
    muted.insert(muteKey(second));
    first.is_hardlink = true;
    assert(scene.ToggleHardlink(first));
    update({makeConnectionKey(first)});
    assert(renderedSample() == 0.0F);
    assert(muted.contains(makeConnectionKey(first)));

    // Adding a parallel hardlink is not a one-to-one replacement.
    master.is_hardlink = true;
    assert(scene.ToggleHardlink(master));
    update({makeConnectionKey(master)});
    assert(renderedSample() == 1.0F);
    assert(muted.contains(makeConnectionKey(first)));
    assert(!muted.contains(makeConnectionKey(master)));
    resetAutomaticConnectionMute("source", muted);
    assert(muted.contains(makeConnectionKey(first)));

    // Docking the destination must not move its explicit hardlink mute.
    assert(scene.ToggleHardlink(master));
    update({makeConnectionKey(master)});
    const std::unordered_set<std::string> active{"source", "second"};
    update({}, {}, &active);
    assert(renderedSample() == 1.0F);
    update();
    assert(renderedSample() == 0.0F);

    // Removing the only hardlink returns its mute to the automatic route.
    assert(scene.ToggleHardlink(first));
    update({makeConnectionKey(first)});
    assert(renderedSample() == 0.0F);

    // Lifting and replacing the source starts a fresh, open automatic route.
    resetAutomaticConnectionMute("source", muted);
    const std::unordered_set<std::string> lifted{"first", "second"};
    update({}, {"source"}, &lifted);
    assert(scene.AddConnection(second));
    update();
    assert(renderedSample() == 1.0F);
    muted.insert(muteKey(second));
    assert(renderedSample() == 0.0F);
    resetAutomaticConnectionMute("source", muted);
    assert(scene.RemoveConnection(second));
    update({}, {"source"});  // Removal and replacement between graph updates.
    assert(renderedSample() == 1.0F);
}
