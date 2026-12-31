#pragma once

#include "core/Scene.h"

#include <string>

namespace lazydash {

/// Read a scene file (format "lazydash.scene/1"): the CoMotion part (workspace, obstacles,
/// robots) and the `lazydash` block (objects, grasp set, parameters).
Scene loadScene(const std::string &path);
/// The same from the text of such a file.
Scene parseScene(const std::string &json_text);

} // namespace lazydash
