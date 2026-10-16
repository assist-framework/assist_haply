#include <assist/haply/Inverse3.h>
#include <assist/core/ObjectFactory.h>

namespace assist::haply {


static int RegisteredObject = core::ObjectFactory::RegisterObject()
.add<Inverse3>("Inverse3");

}
