#include <assist/haply/Inverse3Viewer.h>
#include <assist/gl/visual/OpenglFactory.h>
#include <assist/core/helper/FileRepository.h>

namespace assist::haply {

// meshes of this plugin, found as "Haply/<file>.obj"
static const bool meshesRegistered = [] {
    core::helper::FileRepository::addSearchPath(ASSIST_HAPLY_GL_MESHES, "Haply");
    return true;
}();

int visual_Inverse3 = assist::gl::OpenglFactory::RegisterGL()
.add<Inverse3Viewer>();

}
