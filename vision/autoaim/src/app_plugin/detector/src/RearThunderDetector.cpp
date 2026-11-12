#include "ThunderDetector.hpp"

#include "class_loader.hpp"
#include "plugin_topics.hpp"

// Rear armor detector (gen2): identical ThunderDetector core, wired to
// image_rear -> nn_rear. The rear config (RearThunderDetector.json) sets
// roi_offset_y=0, overriding the front camera's default (112). Armor-only —
// the rune branch is a front-ThunderDetector concern (plan task 8), never
// added here.

RearThunderDetector::RearThunderDetector() : ThunderDetector("RearThunderDetector.json") {}

const char * RearThunderDetector::imageTopic() const
{
    return plugin_topics::kImageRear;
}

const char * RearThunderDetector::nnTopic() const
{
    return plugin_topics::kNnRear;
}

const char * RearThunderDetector::metricTopic() const
{
    return "/det_metrics_rear";
}

REGISTER_PLUGIN("RearThunderDetector", RearThunderDetector)
