#include <cassert>
#include <cmath>
#include <memory>

#include "core/AudioModules.h"
#include "core/AudioRenderPlan.h"
#include "core/SpatialConnection.h"
#include "core/SpatialRoutingGeometry.h"

using namespace soundtable;

std::string muteKey(const Connection& connection)
{
    return makeConnectionMuteKey(connection, PortSignalKind::kAudio);
}

void testTrackedPositionUpdatesKeepMasterLineAndOrientation()
{
    Scene scene;
    assert(scene.AddModule(std::make_unique<OscillatorModule>("source")));
    assert(scene.AddModule(std::make_unique<OutputModule>(MASTER_OUTPUT_ID)));
    ObjectInstance initial(1, "source", 0.6F, 0.0F, 0.0F);
    scene.UpsertObject(initial);
    AudioGraph graph;
    graph.RebuildFromScene(scene);

    // Consecutive camera poses can arrive between routing ticks. The line
    // and control angle must follow the latest pose without a timer repair.
    for (const float x : {0.6001F, 0.5999F, 1.0F}) {
        scene.UpsertObject(ObjectInstance(1, "source", x, 0.0F, 0.1F,
                                          0.01F, 0.0F, 0.0F));
        const auto& object = scene.objects().at(1);
        assert(object.inside_music_area() && graph.routes_directly_to_master("source"));
        assert(std::sin(moduleControlRotation(object, scene, graph.edges())) < -0.999F);
    }

    scene.UpsertObject(ObjectInstance(1, "source", 1.001F, 0.0F, 0.1F));
    assert(!scene.objects().at(1).inside_music_area());
    scene.UpsertObject(initial);
    assert(scene.objects().at(1).inside_music_area());
    assert(scene.DockObject(1));
    assert(!scene.objects().at(1).inside_music_area());
}

void testModuleControlsFaceSingleOutput()
{
    Scene scene;
    assert(scene.AddModule(std::make_unique<OscillatorModule>("source")));
    assert(scene.AddModule(std::make_unique<FilterModule>("filter")));
    assert(scene.AddModule(std::make_unique<SequencerModule>("sequencer")));
    assert(scene.AddModule(std::make_unique<OutputModule>(MASTER_OUTPUT_ID)));
    const auto place = [&](int id, const char* module, float x, float y, bool docked = false) {
        scene.UpsertObject(ObjectInstance(id, module, x, y, 0.0F, docked));
    };
    place(1, "source", 0.6F, 0.0F);
    place(2, "filter", 0.6F, 0.4F);
    place(3, "sequencer", 0.6F, -0.4F);
    place(-1, MASTER_OUTPUT_ID, 0.6F, -0.4F);

    AudioGraph graph;
    const auto faces = [&](int id, float x, float y) {
        const auto angle = moduleControlRotation(scene.objects().at(id), scene, graph.edges());
        // The rotated local up vector is the direction in which the controls face.
        assert(std::abs(std::sin(angle) - x) < 1.0e-5F);
        assert(std::abs(-std::cos(angle) - y) < 1.0e-5F);
    };
    graph.RebuildFromScene(scene);
    faces(1, -1.0F, 0.0F);  // Master is the table centre, not its stored object.

    const Connection automatic{"source", "out", "filter", "in"};
    assert(scene.AddConnection(automatic));
    assert(scene.AddConnection({"sequencer", "out", "source", "in"}));
    graph.RebuildFromScene(scene);
    faces(1, 0.0F, 1.0F);  // Face the Filter, not the incoming Sequencer.
    faces(3, 0.0F, 1.0F);  // MIDI outputs also orient their source.

    place(2, "filter", 0.6F, -0.4F);
    faces(1, 0.0F, -1.0F);  // Follow the target without a topology edit.
    place(2, "filter", -0.4F, 0.4F);
    faces(1, -1.0F, 0.0F);  // Automatic connection is outside its cone.
    place(2, "filter", 0.6F, 0.4F, true);
    faces(1, -1.0F, 0.0F);  // Ignore a docked destination before a graph refresh.

    place(2, "filter", 0.0F, 0.4F);
    assert(scene.ToggleHardlink(automatic));
    graph.RebuildFromScene(scene);
    const float length = std::hypot(0.6F, 0.4F);
    faces(1, -0.6F / length, 0.4F / length);  // Hardlink ignores the cone.

    assert(scene.AddConnection({"source", "out", MASTER_OUTPUT_ID, "in", true}));
    graph.RebuildFromScene(scene);
    faces(1, -1.0F, 0.0F);  // Multiple outputs retain radial orientation.
    place(1, "source", 0.6F, 0.0F, true);
    faces(1, 0.0F, -1.0F);  // Docked controls retain screen orientation.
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
    testTrackedPositionUpdatesKeepMasterLineAndOrientation();
    testModuleControlsFaceSingleOutput();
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
