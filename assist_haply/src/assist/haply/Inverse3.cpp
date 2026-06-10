#include <assist/haply/Inverse3.h>
#include <assist/core/ObjectFactory.h>

namespace assist::haply {


static int GeomagicSchedulerClass = core::ObjectFactory::RegisterObject()
.add<Inverse3>("Inverse3");

}
