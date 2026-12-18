#include <algorithm>
#include <array>
#include <cassert>
#include <iostream>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include "CameraOrientation.h"
#include "MarkerMapping.h"
#include "TrackerEngine.h"
#include "TrackerState.h"

using soundtable::tracker::TrackerEngine;
using soundtable::tracker::TrackedObjectList;

namespace {

bool cameraFlipsMatchExpected()
{
    const auto matches = [](bool horizontal, bool vertical,
                            const std::array<unsigned char, 6>& expected) {
        std::array<unsigned char, 6> pixels{1, 2, 3, 4, 5, 6};
        cv::Mat frame(2, 3, CV_8UC1, pixels.data());
        soundtable::tracker::applyCameraFlips(frame, horizontal, vertical);
        return pixels == expected;
    };
    return matches(false, false, {1, 2, 3, 4, 5, 6}) &&
           matches(true, false, {3, 2, 1, 6, 5, 4}) &&
           matches(false, true, {4, 5, 6, 1, 2, 3}) &&
           matches(true, true, {6, 5, 4, 3, 2, 1});
}

bool tuioLifetimeBridgesOneMissAndRemovesOnSecond()
{
    soundtable::tracker::TrackerState state;
    const soundtable::tracker::TrackedObject a{30}, b{55};
    const auto frame = [&](const TrackedObjectList& detections,
                           const std::vector<std::int32_t>& expectedAlive,
                           const std::vector<int>& expectedRemoved) {
        const auto removed = state.update(detections);
        auto alive = state.aliveSessionIds();
        std::sort(alive.begin(), alive.end());
        return alive == expectedAlive && removed == expectedRemoved;
    };

    return frame({a, b}, {30, 55}, {}) &&   // Placement is immediate.
           frame({b}, {30, 55}, {}) &&      // A single missed detection is not a removal.
           frame({a, b}, {30, 55}, {}) &&   // Recovery resets the miss count.
           frame({b}, {30, 55}, {}) &&
           frame({b}, {55}, {30}) &&       // The next miss removes only A.
           frame({b}, {55}, {}) &&         // Removal is reported once.
           frame({a, b}, {30, 55}, {}) &&   // Re-placement is immediate too.
           frame({}, {30, 55}, {}) &&      // An entirely blank frame is also tolerated.
           frame({a}, {30}, {55}) &&
           frame({}, {30}, {}) &&
           frame({}, {}, {30});           // Confirmed empty table.
}

bool legacyOscRemovesOnFifteenthMiss()
{
    soundtable::tracker::TrackerState state{15};
    if (!state.update({{30}}).empty()) {
        return false;
    }
    for (int i = 0; i < 14; ++i) {
        if (!state.update({}).empty()) {
            return false;
        }
    }
    return state.update({}) == std::vector<int>{30};
}

bool unknownCameraDetectionDoesNotBecomeMaster()
{
    using soundtable::tracker::mappedSymbolId;
    using soundtable::tracker::retainMappedDetections;
    const soundtable::tracker::TrackedObject sample{24, 0.4F, 0.69F, 3.08F};
    const soundtable::tracker::TrackedObject inverse{132, 0.4F, 0.69F, 6.22F};
    TrackedObjectList detections{sample, inverse};
    retainMappedDetections(detections);
    soundtable::tracker::TrackerState state;

    return detections.size() == 1 && detections.front().id == sample.id &&
           mappedSymbolId(sample.id) == 24 && mappedSymbolId(46) == 24 &&
           mappedSymbolId(53) == 0 && !mappedSymbolId(inverse.id) &&
           state.update(detections).empty() &&
           state.aliveSessionIds() == std::vector<std::int32_t>{24};
}

cv::Mat loadFiducialImage(const std::string& filename)
{
    std::vector<std::string> candidates{
        filename,
        "tests/" + filename,
        "../tests/" + filename,
        "../../tests/" + filename,
    };

#ifdef SOUNDTABLE_SOURCE_DIR
    candidates.push_back(std::string(SOUNDTABLE_SOURCE_DIR) + "/tests/" + filename);
#endif

    for (const auto& path : candidates) {
        cv::Mat img = cv::imread(path, cv::IMREAD_GRAYSCALE);
        if (!img.empty()) {
            return img;
        }
    }

    std::cerr << "soundtable-tracker-tests: could not load fiducial image '"
              << filename << "' from any known path" << std::endl;
    assert(false && "Failed to load fiducial PNG for tracker test");
    return {};
}

int expectedIdFromFilename(const std::string& filename)
{
    const auto underscorePos = filename.find_last_of('_');
    const auto dotPos = filename.find_last_of('.');
    assert(underscorePos != std::string::npos);
    assert(dotPos != std::string::npos);
    assert(dotPos > underscorePos);

    const std::string idStr = filename.substr(underscorePos + 1, dotPos - underscorePos - 1);
    return std::stoi(idStr);
}

} // namespace

int main()
{
    if (!cameraFlipsMatchExpected()) {
        std::cerr << "soundtable-tracker-tests: unexpected camera orientation\n";
        return 1;
    }
    if (!tuioLifetimeBridgesOneMissAndRemovesOnSecond()) {
        std::cerr << "soundtable-tracker-tests: unexpected TUIO session lifetime\n";
        return 1;
    }
    if (!legacyOscRemovesOnFifteenthMiss()) {
        std::cerr << "soundtable-tracker-tests: unexpected legacy OSC removal timing\n";
        return 1;
    }
    if (!unknownCameraDetectionDoesNotBecomeMaster()) {
        std::cerr << "soundtable-tracker-tests: unexpected camera marker mapping\n";
        return 1;
    }

    // Load the first image to initialise the engine dimensions
    const std::string firstFile = "fiducial_30.jpg";
    const cv::Mat firstImage = loadFiducialImage(firstFile);
    assert(!firstImage.empty());

    std::string error;
    TrackerEngine engine;
    assert(engine.initialise(0, firstImage.cols, firstImage.rows, error));

    const std::vector<std::string> files{"fiducial_30.jpg", "fiducial_55.jpg"};

    for (const auto& file : files) {
        const cv::Mat img = (file == firstFile) ? firstImage : loadFiducialImage(file);
        const TrackedObjectList objects = engine.processFrame(img);
        assert(!objects.empty());

        const int expectedId = expectedIdFromFilename(file);
        std::cout << "soundtable-tracker-tests: file " << file << " (expected ID "
                  << expectedId << ") -> IDs:";

        bool foundExpectedId = false;
        for (const auto& obj : objects) {
            std::cout << " " << obj.id;
            if (obj.id == expectedId) {
                foundExpectedId = true;
            }
        }
        std::cout << std::endl;

        assert(foundExpectedId && "Expected amoeba ID matching filename in TrackerEngine output");
    }

    std::cout << "soundtable-tracker-tests: OK" << std::endl;
    return 0;
}
