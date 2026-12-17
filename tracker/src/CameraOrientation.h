#pragma once

#include <opencv2/core.hpp>

namespace soundtable::tracker {

inline void applyCameraFlips(cv::Mat& frame, bool horizontal, bool vertical)
{
    if (horizontal || vertical) {
        cv::flip(frame, frame, horizontal ? (vertical ? -1 : 1) : 0);
    }
}

}  // namespace soundtable::tracker
